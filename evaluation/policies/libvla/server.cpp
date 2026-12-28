/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 *
 * @file server.cpp
 * @brief Serve a resident robot policy over a ZeroMQ TCP socket.
 */
#include <arpa/inet.h>
#include <msgpack.hpp>
#include <poll.h>
#include <unistd.h>
#include <vla_service.h>
#include <zmq.hpp>

#include <algorithm>
#include <cerrno>
#include <charconv>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdint>
#include <fstream>
#include <iostream>
#include <map>
#include <random>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace {
using Clock = std::chrono::steady_clock;
using Request = std::map<std::string, msgpack::object>;
volatile std::sig_atomic_t stopping = 0;

void stop(int) {
    stopping = 1;
}

std::string ipv4(const std::string& text) {
    in_addr addr{};
    if (inet_pton(AF_INET, text.c_str(), &addr) != 1 || addr.s_addr == INADDR_ANY) {
        throw std::invalid_argument("Expected a specific IPv4 address: " + text);
    }
    return text;
}

// The optional launcher owns stdin. A closed pipe ends only this server, even on a lost client.
bool input_closed() {
    pollfd input{STDIN_FILENO, POLLIN, 0};
    if (poll(&input, 1, 0) <= 0) return false;
    char byte;
    return read(STDIN_FILENO, &byte, 1) <= 0;
}

double elapsed_ms(Clock::time_point start) {
    return std::chrono::duration<double, std::milli>(Clock::now() - start).count();
}

struct PolicyInfo {
    std::string backend, model, instance_id;
    uint32_t seed = 12345;
    uint64_t model_bytes = 0, mmproj_bytes = 0, predictions = 0;
    double load_ms = 0;
    MSGPACK_DEFINE_MAP(backend, model, instance_id, seed, model_bytes, mmproj_bytes, predictions, load_ms);
};

uint64_t file_size(const std::string& path) {
    std::ifstream file(path, std::ios::binary | std::ios::ate);
    if (!file || file.tellg() <= 0) {
        throw std::runtime_error("Missing or empty model file: " + path);
    }
    return static_cast<uint64_t>(file.tellg());
}

template <typename Action>
struct Prediction {
    uint64_t id;
    size_t steps;
    Action action;
    double predict_ms;
    std::string instance_id;
    uint64_t predictions;
    std::string type = "predict";
    MSGPACK_DEFINE_MAP(id, type, steps, action, predict_ms, instance_id, predictions);
};

uint32_t number(const std::string& text) {
    uint32_t value;
    const auto end = text.data() + text.size();
    const auto result = std::from_chars(text.data(), end, value);
    if (result.ec != std::errc() || result.ptr != end) {
        throw std::invalid_argument("Invalid unsigned integer: " + text);
    }
    return value;
}

bool valid(const std::vector<float>& values, size_t size) {
    return values.size() == size &&
        std::all_of(values.begin(), values.end(), [](float x) { return std::isfinite(x); });
}

const std::map<std::string, size_t> gr1_joints = {
    {"left_arm", 7}, {"right_arm", 7}, {"left_hand", 6}, {"right_hand", 6}, {"waist", 3}};

vla::Observation decode(const Request& req, const std::string& backend) {
    const bool g1 = backend == "gr00t_n17";
    const bool humanoid = g1 || backend == "gr00t_n15_robocasa_gr1";
    const int width = g1 ? 320 : 256;
    const int height = g1 ? 240 : 256;
    if (req.at("width").as<int>() != width || req.at("height").as<int>() != height) {
        throw std::invalid_argument("Unexpected camera dimensions");
    }
    vla::Observation obs;
    obs.instruction = req.at("instruction").as<std::string>();
    if (obs.instruction.empty()) throw std::invalid_argument("Missing instruction");
    if (humanoid) {
        static const std::map<std::string, size_t> g1_state = {
            {"left_leg", 6}, {"right_leg", 6}, {"waist", 3}, {"left_arm", 7}, {"right_arm", 7},
            {"left_hand", 7}, {"right_hand", 7}, {"projected_gravity", 3}};
        const auto& widths = g1 ? g1_state : gr1_joints;
        obs.state = req.at("state").as<decltype(obs.state)>();
        if (obs.state.size() != widths.size()) throw std::invalid_argument("Unexpected state field count");
        for (const auto& [key, count] : widths) {
            if (!valid(obs.state.at(key), count)) throw std::invalid_argument("Invalid state: " + key);
        }
    } else {
        obs.state["state"] = req.at("state").as<std::vector<float>>();
        if (!valid(obs.state.at("state"), 8)) throw std::invalid_argument("Expected eight finite state values");
    }
    const auto images = req.at("cameras").as<Request>();
    if (images.size() != (humanoid ? 1u : 2u)) throw std::invalid_argument("Unexpected camera count");
    auto camera = [&](const char* key) {
        const auto& image = images.at(key);
        if (image.type != msgpack::type::BIN || image.via.bin.size != static_cast<size_t>(width * height * 3)) {
            throw std::invalid_argument("Expected packed RGB8 frames");
        }
        // The caller keeps the unpacked message alive until Predict returns.
        obs.cameras[key] = {reinterpret_cast<const uint8_t*>(image.via.bin.ptr), image.via.bin.size, width, height};
    };
    if (humanoid) {
        camera("ego_view");
    } else {
        camera(backend == "smolvla" ? "camera1" : "agent");
        camera(backend == "smolvla" ? "camera2" : "wrist");
    }
    return obs;
}

msgpack::sbuffer error_reply(uint64_t id, const std::string& error) {
    msgpack::sbuffer reply;
    msgpack::packer<msgpack::sbuffer> pack(reply);
    pack.pack_map(2).pack("id").pack(id).pack("error").pack(error);
    return reply;
}

msgpack::sbuffer respond(const zmq::message_t& packet, vla::Policy& policy, PolicyInfo& info) {
    uint64_t id = 0;
    msgpack::sbuffer reply;
    try {
        const msgpack::unpack_limit limits(8, 8, 4096, 320 * 240 * 3, 0, 3);
        size_t offset = 0;
        const auto message = msgpack::unpack(static_cast<const char*>(packet.data()), packet.size(), offset,
                                            nullptr, nullptr, limits);
        const auto req = message.get().as<Request>();
        id = req.at("id").as<uint64_t>();
        if (offset != packet.size()) {
            throw std::invalid_argument("Unexpected trailing data");
        }
        const auto type = req.at("type").as<std::string>();
        if (type == "hello") {
            msgpack::packer<msgpack::sbuffer> pack(reply);
            pack.pack_map(3).pack("id").pack(id).pack("type").pack(type).pack("policy").pack(info);
        } else if (type == "predict") {
            if (req.at("predictions").as<uint64_t>() != info.predictions) {
                throw std::runtime_error("Unexpected prediction sequence; another client used this policy");
            }
            const auto obs = decode(req, info.backend);
            // Even a failed Predict may consume the shared random stream.
            ++info.predictions;
            const auto start = Clock::now();
            auto chunk = policy.Predict(obs);
            const double ms = elapsed_ms(start);
            if (info.backend == "gr00t_n17" || info.backend == "gr00t_n15_robocasa_gr1") {
                static const std::map<std::string, size_t> g1_actions = {
                    {"motion_token", 64}, {"left_hand_joints", 7}, {"right_hand_joints", 7}};
                const bool g1 = info.backend == "gr00t_n17";
                const auto& widths = g1 ? g1_actions : gr1_joints;
                if (chunk.steps != (g1 ? 64u : 16u) || chunk.fields.size() != widths.size()) {
                    throw std::runtime_error("Invalid action chunk for " + info.backend);
                }
                for (const auto& [key, count] : widths) {
                    if (!valid(chunk.fields.at(key), chunk.steps * count)) {
                        throw std::runtime_error("Invalid action: " + key);
                    }
                }
                msgpack::pack(reply, Prediction<decltype(chunk.fields)>{
                    id, chunk.steps, std::move(chunk.fields), ms, info.instance_id, info.predictions});
            } else {
                auto& action = chunk.fields.at("action");
                const size_t steps = info.backend == "molmoact2_libero" ? 10u :
                                    info.backend == "gr00t_n17_libero" ? 16u : 50u;
                if (chunk.steps != steps || !valid(action, chunk.steps * 7)) {
                    throw std::runtime_error("Invalid LIBERO action chunk");
                }
                msgpack::pack(reply, Prediction<std::vector<float>>{
                    id, chunk.steps, std::move(action), ms, info.instance_id, info.predictions});
            }
        } else {
            throw std::invalid_argument("Unknown request type");
        }
    } catch (const std::exception& error) {
        return error_reply(id, error.what());
    }
    return reply;
}
}  // namespace

int main(int argc, char** argv) {
    try {
        PolicyInfo info;
        uint32_t port = 28659;
        std::string address = "127.0.0.1", allowed;
        bool exit_on_eof = false;
        for (int i = 1; i < argc; ++i) {
            const std::string key = argv[i];
            if (key == "--exit-on-eof") {
                exit_on_eof = true;
                continue;
            }
            if (i + 1 == argc) {
                throw std::invalid_argument("Missing value for " + key);
            }
            const std::string value = argv[++i];
            if (key == "--backend") {
                info.backend = value;
            } else if (key == "--model-dir") {
                info.model = value;
            } else if (key == "--bind") {
                address = ipv4(value);
            } else if (key == "--allow-ip") {
                allowed = ipv4(value);
            } else if (key == "--port") {
                port = number(value);
            } else if (key == "--seed") {
                info.seed = number(value);
            } else {
                throw std::invalid_argument("Unknown option: " + key);
            }
        }
        if ((info.backend != "pi0_libero" && info.backend != "smolvla" &&
                info.backend != "molmoact2_libero" && info.backend != "gr00t_n17" &&
                info.backend != "gr00t_n17_libero" && info.backend != "gr00t_n15_robocasa_gr1") ||
            info.model.empty() || !port || port > 65535) {
            throw std::invalid_argument("Usage: policy_server --backend pi0_libero|smolvla|molmoact2_libero|gr00t_n17|"
                                        "gr00t_n17_libero|gr00t_n15_robocasa_gr1 "
                                        "--model-dir DIR [--seed N] [--bind IPv4] [--port N] "
                                        "[--allow-ip IPv4] [--exit-on-eof]");
        }

        vla::ModelConfig config;
        config.backend = info.backend;
        config.noise_seed = info.seed;
        config.assets = info.model + "/model.gguf";
        config.auxiliary = info.model + "/mmproj.gguf";
        info.model_bytes = file_size(config.assets);
        info.mmproj_bytes = file_size(config.auxiliary);
        std::random_device entropy;
        info.instance_id = std::to_string(std::uniform_int_distribution<uint64_t>{}(entropy));
        const auto endpoint = "tcp://" + address + ":" + std::to_string(port);
        std::signal(SIGINT, stop);
        std::signal(SIGTERM, stop);
        zmq::context_t context(1);
        zmq::socket_t socket(context, zmq::socket_type::rep);
        socket.set(zmq::sockopt::linger, 0);
        socket.set(zmq::sockopt::rcvtimeo, 500);
        socket.set(zmq::sockopt::maxmsgsize, int64_t{1024 * 1024});
        if (!allowed.empty() &&
            zmq_setsockopt(socket.handle(), ZMQ_TCP_ACCEPT_FILTER, allowed.data(), allowed.size()) < 0) {
            throw zmq::error_t();
        }
        socket.bind(endpoint);
        const auto start = Clock::now();
        auto policy = vla::LoadPolicy(config);
        info.load_ms = elapsed_ms(start);
        std::cout << info.backend << " ready on " << endpoint << " (" << info.load_ms << " ms)" << std::endl;

        bool multipart = false;
        while (!stopping && !(exit_on_eof && input_closed())) {
            zmq::message_t packet;
            if (!socket.recv(packet, zmq::recv_flags::none)) continue;
            // REP can reply only after the last frame. Never run a partial request.
            if (packet.more()) {
                multipart = true;
                continue;
            }
            const auto reply = multipart ? error_reply(0, "Expected a single request frame") :
                respond(packet, *policy, info);
            multipart = false;
            socket.send(zmq::buffer(reply.data(), reply.size()), zmq::send_flags::none);
        }
    } catch (const zmq::error_t& e) {
        if (stopping && e.num() == EINTR) return 0;
        std::cerr << e.what() << std::endl;
        return 1;
    } catch (const std::exception& e) {
        std::cerr << e.what() << std::endl;
        return 1;
    }
    return 0;
}
