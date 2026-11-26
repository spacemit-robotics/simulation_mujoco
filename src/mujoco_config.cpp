/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 *
 * @file mujoco_config.cpp
 * @brief 机器人配置加载实现
 *
 * 从 YAML 读取 simulation.mujoco 节点下的仿真参数。
 * robot_name / num_dof / xml_path 由调用方传入。
 */

#include "mujoco_sim.h"
#include "scene_loader.h"

#include <yaml-cpp/yaml.h>

#include <filesystem>  // NOLINT(build/c++17)
#include <stdexcept>
#include <string>

namespace fs = std::filesystem;

namespace mujoco_sim {

std::vector<std::string> ReadSceneFiles(const std::string &yaml_path) {
    const auto scenes = YAML::LoadFile(yaml_path)["simulation"]["mujoco"]["scene_files"];
    if (!scenes) return {};
    auto files = scenes.as<std::vector<std::string>>();
    if (files.size() > 9) throw std::invalid_argument("scene_files: maximum nine scenes");
    for (const auto &name : files) {
        if (fs::path(name).filename() != name || fs::path(name).extension() != ".xml")
            throw std::invalid_argument("scene_files: expected XML filenames");
    }
    return files;
}

MujocoConfig MujocoConfig::FromYaml(const std::string &yaml_path,
                                    const std::string &robot_name,
                                    int num_dof,
                                    const std::string &xml_path) {
    const fs::path yaml_abs = fs::absolute(yaml_path);
    if (!fs::exists(yaml_abs)) {
        throw std::runtime_error("[MujocoConfig] 配置文件不存在: " + yaml_abs.string());
    }

    YAML::Node cfg = YAML::LoadFile(yaml_abs.string());

    MujocoConfig config;

    // ==================== 调用方传入的参数 ====================

    config.name = robot_name;
    config.num_dof = num_dof;
    config.xml_path = xml_path;

    if (!fs::exists(config.xml_path)) {
        throw std::runtime_error("[MujocoConfig] MuJoCo XML 文件不存在: " + config.xml_path);
    }

    // ==================== simulation.mujoco 配置 ====================

    const YAML::Node common = cfg["simulation"]["mujoco"];
    if (!common) {
        throw std::runtime_error("[MujocoConfig] 配置文件缺少 simulation.mujoco 节点");
    }

    // 场景级覆盖：simulation.mujoco.scenes.<场景文件名> 下的同名参数优先于公共值
    YAML::Node sim = YAML::Clone(common);
    const std::string scene = fs::path(config.xml_path).filename().string();
    const YAML::Node scenes = common["scenes"];
    if (scenes && !scenes.IsMap()) {
        throw std::runtime_error("[MujocoConfig] simulation.mujoco.scenes 必须按场景文件名组织");
    }
    if (scenes && scenes[scene]) {
        const YAML::Node overrides = scenes[scene];
        if (!overrides.IsMap()) {
            throw std::runtime_error("[MujocoConfig] simulation.mujoco.scenes." + scene + " 必须是参数表");
        }
        for (const auto &entry : overrides) {
            const std::string key = entry.first.as<std::string>();
            if (key != "init_height" && key != "assist_height" && key != "assist_kp" &&
                key != "assist_kd" && key != "sim_dt" && key != "viewer") {
                throw std::runtime_error("[MujocoConfig] simulation.mujoco.scenes." + scene +
                    " 不支持参数 " + key);
            }
            sim[key] = entry.second;
        }
    }

    // ==================== 仿真参数 ====================

    config.init_height = sim["init_height"] ? sim["init_height"].as<double>() : 0.85;
    config.assist_height = sim["assist_height"] ? sim["assist_height"].as<double>() : 0.75;

    if (!sim["sim_dt"]) {
        throw std::runtime_error("[MujocoConfig] 配置文件缺少 simulation.mujoco.sim_dt");
    }
    config.sim_dt = sim["sim_dt"].as<double>();
    if (!(config.sim_dt > 0.0)) {
        throw std::runtime_error("[MujocoConfig] simulation.mujoco.sim_dt 必须大于 0");
    }
    config.viewer = sim["viewer"] ? sim["viewer"].as<bool>() : true;

    config.assist_kp = sim["assist_kp"] ? sim["assist_kp"].as<double>() : 500.0;
    config.assist_kd = sim["assist_kd"] ? sim["assist_kd"].as<double>() : 100.0;

    // default_joint_pos / kp / kd 由 Simulator 构造函数从外部传入，不在此处读取。

    return config;
}

}  // namespace mujoco_sim
