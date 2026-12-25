/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 * @file scene_loader.h
 * @brief Prepare replacement MuJoCo worlds off the physics thread.
 */
#ifndef SCENE_LOADER_H
#define SCENE_LOADER_H

#include <mujoco/mujoco.h>
#include "mujoco_sim.h"
#include "tool_model.h"

#include <condition_variable>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace mujoco_sim {

std::vector<std::string> ReadSceneFiles(const std::string &yaml_path);

struct SceneBundle {
    std::string path;
    std::unique_ptr<ToolModel> tool;
    std::function<void()> activate;
    mjModel *model = nullptr, *view = nullptr;
    mjData *data = nullptr, *front = nullptr, *back = nullptr;
    ~SceneBundle();
    bool Transfer(const mjModel *old, mjData *state, bool movable_scene = false);
};

class SceneLoader {
public:
    SceneLoader(bool viewer, double timestep, std::string active);
    ~SceneLoader();
    bool Request(const std::string &path, ScenePrepareFn prepare);
    std::unique_ptr<SceneBundle> Take();
    void Release(std::unique_ptr<SceneBundle> retired, bool switched,
        const std::string &reason = "different robot or changed support/contact");
    std::string StatusText();
private:
    void Work();
    const bool viewer_;
    const double timestep_;
    bool stop_ = false, busy_ = false;
    std::mutex mutex_;
    std::condition_variable cv_;
    std::string requested_, active_, status_;
    ScenePrepareFn prepare_;
    std::unique_ptr<SceneBundle> ready_, retired_;
    std::thread worker_;
};
}  // namespace mujoco_sim
#endif  // SCENE_LOADER_H
