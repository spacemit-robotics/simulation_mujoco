/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 *
 * @file test_scene_settings.cpp
 * @brief Check per-scene simulator parameters and the hang assist among heavy scene bodies
 */

#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>  // NOLINT(build/c++17)
#include <fstream>
#include <iostream>
#include <optional>
#include <stdexcept>
#include <sstream>
#include <string>
#include <thread>

#include "mujoco_sim.h"

namespace {

void Check(bool condition, const std::string &message) {
    if (!condition) throw std::runtime_error(message);
}

bool Near(double a, double b, double tolerance) {
    return std::abs(a - b) <= tolerance;
}

void TestSceneOverrides(const std::string &dir) {
    const std::string yaml = dir + "/scene_settings.yaml";
    const auto scene = mujoco_sim::MujocoConfig::FromYaml(yaml, "test", 2, dir + "/scene_settings.xml");
    Check(Near(scene.sim_dt, 0.002, 1e-12) && Near(scene.assist_kd, 150.0, 1e-12),
        "parameters listed for the scene must replace the common ones");
    Check(Near(scene.init_height, 1.0, 1e-12) && Near(scene.assist_kp, 500.0, 1e-12) && !scene.viewer,
        "parameters the scene does not list must keep the common value");

    const auto other = mujoco_sim::MujocoConfig::FromYaml(yaml, "test", 2, dir + "/auxiliary_actuators.xml");
    Check(Near(other.sim_dt, 0.001, 1e-12) && Near(other.assist_kd, 100.0, 1e-12) &&
        Near(other.init_height, 1.0, 1e-12), "a scene without an entry must use the common parameters");

    bool rejected = false;
    try {
        mujoco_sim::MujocoConfig::FromYaml(dir + "/scene_settings_invalid.yaml", "test", 2,
            dir + "/scene_settings.xml");
    } catch (const std::runtime_error &) {
        rejected = true;
    }
    Check(rejected, "a parameter that cannot be set per scene must be rejected");
}

void TestHangAssist(const std::string &dir) {
    mujoco_sim::Simulator simulator(dir + "/scene_settings.yaml", "test", 2,
        dir + "/scene_settings.xml", {0.0, 0.0}, {20.0, 20.0}, {1.0, 1.0}, true);
    Check(Near(simulator.GetConfig().sim_dt, 0.002, 1e-12), "the simulator must use the scene's time step");

    int steps = 0;
    double lowest = 1.0, highest = 1.0;
    simulator.Run([&](const mujoco_sim::SimState &state) -> std::optional<mujoco_sim::SimControl> {
        lowest = std::min(lowest, state.base_pos[2]);
        highest = std::max(highest, state.base_pos[2]);
        mujoco_sim::SimControl control;
        control.enable = true;
        control.target_pos = {0.0, 0.0};
        control.target_vel = {0.0, 0.0};
        control.kp = {20.0, 20.0};
        control.kd = {1.0, 1.0};
        return control;
    }, [&]() { return ++steps <= 500; });

    // The assist carries the robot's own weight only: the scene's bodies are far heavier.
    Check(lowest > 0.98 && highest < 1.02, "the hang assist must hold the robot at assist_height");
    Check(Near(simulator.GetSimTime(), 500 * 0.002, 1e-9), "simulated time must advance by the scene's time step");
}

// A slow world can accumulate a sizeable wall-time lag. A lighter world must
// not run seconds of control callbacks in a burst when it takes over.
void TestPacingAfterStall(const std::string &dir) {
    mujoco_sim::Simulator simulator(dir + "/scene_settings.yaml", "test", 2,
        dir + "/scene_settings.xml", {0.0, 0.0}, {20.0, 20.0}, {1.0, 1.0}, true);
    int steps = 0;
    std::chrono::steady_clock::time_point resumed;
    simulator.Run([&](const auto &) -> std::optional<mujoco_sim::SimControl> {
        if (++steps == 1) {
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
            resumed = std::chrono::steady_clock::now();
        }
        return std::nullopt;
    }, [&] { return steps < 31; });
    Check(Near(simulator.GetSimTime(), 31 * 0.002, 1e-9), "a stall must not skip simulation steps");
    Check(std::chrono::steady_clock::now() - resumed >= std::chrono::milliseconds(45),
        "after a stall, the simulator must not sprint ahead of the controller");
}

// Switch scenes while running: the robot's own weight, the scene's hang height, and no change of time step.
void TestSceneSwitch(const std::string &dir) {
    namespace fs = std::filesystem;
    const fs::path work = fs::temp_directory_path() / ("mujoco_scene_switch_" +
        std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
    fs::create_directory(work);
    std::ifstream source(dir + "/scene_settings.xml");
    std::stringstream text;
    text << source.rdbuf();
    const std::string plain = text.str();
    std::string heavy = plain;
    heavy.insert(heavy.find("<body name=\"cabinet\""),
        "<body name=\"wall\" pos=\"0 4 1\"><geom type=\"box\" size=\"1 0.1 1\" mass=\"900\"/></body>\n");
    std::ofstream(work / "plain.xml") << plain;
    std::ofstream(work / "heavy.xml") << heavy;
    std::ofstream(work / "slow.xml") << plain;
    std::ofstream(work / "robot.yaml") << "simulation:\n  mujoco:\n    sim_dt: 0.001\n    viewer: false\n"
        "    init_height: 1.0\n    assist_height: 1.0\n"
        "    scene_files: [plain.xml, absent.xml, heavy.xml, slow.xml]\n    scenes:\n"
        "      heavy.xml: {assist_height: 1.1}\n      slow.xml: {sim_dt: 0.002}\n";

    std::string active = "plain.xml";
    double height = 0.0;
    {
        mujoco_sim::Simulator simulator((work / "robot.yaml").string(), "test", 2,
            (work / "plain.xml").string(), {0.0, 0.0}, {20.0, 20.0}, {1.0, 1.0}, true);
        simulator.SetSceneChangedCallback([&](const std::string &path) {
            active = fs::path(path).filename().string();
        });
        const auto run = [&](double seconds) {
            const double end = simulator.GetSimTime() + seconds;
            simulator.Run([&](const mujoco_sim::SimState &state) -> std::optional<mujoco_sim::SimControl> {
                height = state.base_pos[2];
                return std::nullopt;
            }, [&]() { return simulator.GetSimTime() < end; });
        };
        // The loader takes one request at a time: retry until the previous one is finished.
        const auto request = [&](std::size_t index) {
            for (int i = 0; i < 50 && !simulator.RequestScene(index); ++i) run(0.02);
            run(0.5);
        };
        request(2);
        Check(active == "plain.xml", "a scene with another time step must not replace the running one");
        request(1);
        Check(active == "heavy.xml", "an uninstalled scene must not occupy a menu slot");
        Check(Near(simulator.GetConfig().sim_dt, 0.001, 1e-12), "the time step must not change while running");
        run(2.0);
    }
    fs::remove_all(work);
    Check(Near(height, 1.1, 0.02), "the hang assist must hold the robot at the new scene's height");
}

}  // namespace

int main(int argc, char **argv) {
    if (argc != 2) {
        std::cerr << "usage: test_mujoco_scene_settings <tests directory>" << std::endl;
        return 2;
    }
    try {
        TestSceneOverrides(argv[1]);
        TestHangAssist(argv[1]);
        TestPacingAfterStall(argv[1]);
        TestSceneSwitch(argv[1]);
    } catch (const std::exception &error) {
        std::cerr << "FAILED: " << error.what() << std::endl;
        return 1;
    }
    std::cout << "scene setting tests passed" << std::endl;
    return 0;
}
