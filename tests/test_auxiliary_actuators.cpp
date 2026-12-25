/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 *
 * @file test_auxiliary_actuators.cpp
 * @brief Check actuator-mapped body joints, auxiliary actuators and the scene keyframe
 */

#include <mujoco/mujoco.h>

#include <cmath>
#include <iostream>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include "mujoco_sim.h"

namespace {

void Check(bool condition, const std::string &message) {
    if (!condition) throw std::runtime_error(message);
}

bool Near(double a, double b, double tolerance) {
    return std::abs(a - b) <= tolerance;
}

mujoco_sim::AuxiliaryActuators Fingers() {
    mujoco_sim::AuxiliaryActuators auxiliary;
    // Listed in the reverse of the model order: the mapping is by name.
    auxiliary.names = {"finger_b", "finger_a"};
    auxiliary.default_pos = {0.2, -0.3};
    auxiliary.kp = {2.0, 2.0};
    auxiliary.kd = {0.1, 0.1};
    return auxiliary;
}

void TestResetAndTracking(const std::string &dir) {
    const std::vector<double> default_pos = {0.3, -0.2};
    mujoco_sim::Simulator simulator(dir + "/auxiliary_actuators.yaml", "test", 2,
        dir + "/auxiliary_actuators.xml", default_pos, {20.0, 20.0}, {1.0, 1.0}, true, Fingers());

    int steps = 0;
    double previous_time = -1.0;
    double door = -1.0, box_x = -1.0;
    simulator.SetObserveCallback([&](const mujoco_sim::SimState &,
            const mujoco_sim::ObserveFrame &frame) {
        const auto *model = static_cast<const mjModel *>(frame.model);
        const auto *data = static_cast<const mjData *>(frame.data);
        const int finger = mj_name2id(model, mjOBJ_GEOM, "aux_active_finger");
        const int cover = mj_name2id(model, mjOBJ_GEOM, "aux_idle_cover");
        const bool active = steps >= 400 && (steps < 600 || steps >= 700);
        Check(data->time > previous_time, "changing tools must not rewind physics");
        previous_time = data->time;
        Check(finger >= 0 && cover >= 0 && (model->geom_contype[finger] != 0) == active &&
            (model->geom_conaffinity[finger] != 0) == active &&
            (model->geom_rgba[4 * finger + 3] > 0) == active &&
            (model->geom_rgba[4 * cover + 3] > 0) != active, "tool visibility and collision mismatch");
        Check(frame.geom_alpha && frame.geom_alpha->size() == 2, "missing tool visibility changes");
        for (const auto &[id, alpha] : *frame.geom_alpha)
            Check(alpha == model->geom_rgba[4 * id + 3], "inconsistent camera and physics tool");
        door = data->qpos[model->jnt_qposadr[mj_name2id(model, mjOBJ_JOINT, "door_joint")]];
        box_x = data->qpos[model->jnt_qposadr[mj_name2id(model, mjOBJ_JOINT, "box_joint")]];
        Check(frame.base_body_id == mj_name2id(model, mjOBJ_BODY, "base"),
            "floating base must be the robot root, not the first free body");
    });

    simulator.Reset();
    const auto initial = simulator.GetState();
    Check(initial.num_dof == 2 && Near(initial.joint_pos[0], 0.3, 1e-12) &&
        Near(initial.joint_pos[1], -0.2, 1e-12), "body joints must reset to default_joint_pos");
    Check(initial.aux_joint_pos.size() == 2 && Near(initial.aux_joint_pos[0], 0.2, 1e-12) &&
        Near(initial.aux_joint_pos[1], -0.3, 1e-12), "auxiliary joints must reset to default_pos");
    Check(Near(initial.base_pos[0], 0.0, 1e-12) && Near(initial.base_pos[1], 0.0, 1e-12) &&
        Near(initial.base_pos[2], 1.0, 1e-12) && Near(initial.base_quat[0], 1.0, 1e-12),
        "robot base must reset to the origin at init_height");

    mujoco_sim::SimState last;
    simulator.Run([&](const mujoco_sim::SimState &state) -> std::optional<mujoco_sim::SimControl> {
        last = state;
        mujoco_sim::SimControl control;
        control.enable = true;
        control.target_pos = {0.6, -0.4};
        control.target_vel = {0.0, 0.0};
        control.kp = {20.0, 20.0};
        control.kd = {1.0, 1.0};
        // Auxiliary targets arrive later than the body command; the defaults hold until then.
        if (steps >= 400 && (steps < 600 || steps >= 700)) control.aux_target_pos = {-0.5, 0.4};
        if (steps == 399) {
            Check(Near(state.aux_joint_pos[0], 0.2, 0.05) && Near(state.aux_joint_pos[1], -0.3, 0.05),
                "auxiliary joints must hold default_pos without a target");
        }
        return control;
    }, [&]() { return ++steps <= 1200; });

    Check(Near(door, 0.4, 0.02), "scene_init keyframe must set the scene joint");
    Check(Near(box_x, 1.0, 0.02), "scene_init keyframe must place the free scene object");
    Check(Near(last.joint_pos[0], 0.6, 0.02) && Near(last.joint_pos[1], -0.4, 0.02),
        "body joints must track their targets through the actuator mapping");
    Check(Near(last.aux_joint_pos[0], -0.5, 0.05) && Near(last.aux_joint_pos[1], 0.4, 0.05),
        "auxiliary joints must track their targets");
    Check(last.aux_joint_vel.size() == 2, "auxiliary velocity size");
}

void TestModelWithoutAuxiliary(const std::string &dir) {
    auto auxiliary = Fingers();
    auxiliary.names = {"absent_a", "absent_b"};
    mujoco_sim::Simulator simulator(dir + "/auxiliary_actuators.yaml", "test", 2,
        dir + "/auxiliary_actuators.xml", {0.0, 0.0}, {50.0, 50.0}, {2.0, 2.0}, true, auxiliary);
    simulator.Reset();
    const auto state = simulator.GetState();
    Check(state.aux_joint_pos.empty() && state.aux_joint_vel.empty(),
        "a model without the auxiliary actuators must report no auxiliary joints");
    mujoco_sim::SimControl control;
    control.enable = true;
    control.target_pos = {0.0, 0.0};
    control.target_vel = {0.0, 0.0};
    control.kp = {50.0, 50.0};
    control.kd = {2.0, 2.0};
    control.aux_target_pos = {0.1, 0.1};
    simulator.SetControl(control);  // Ignored without auxiliary actuators.
}

void TestRejectedConfigurations(const std::string &dir) {
    const auto construct = [&](const mujoco_sim::AuxiliaryActuators &auxiliary) {
        mujoco_sim::Simulator simulator(dir + "/auxiliary_actuators.yaml", "test", 2,
            dir + "/auxiliary_actuators.xml", {0.0, 0.0}, {}, {}, true, auxiliary);
    };
    const auto rejected = [&](const mujoco_sim::AuxiliaryActuators &auxiliary) {
        try {
            construct(auxiliary);
        } catch (const std::runtime_error &) {
            return true;
        }
        return false;
    };
    auto partial = Fingers();
    partial.names = {"finger_a", "absent"};
    Check(rejected(partial), "a model with only part of the auxiliary actuators must be rejected");
    auto sizes = Fingers();
    sizes.kp = {2.0};
    Check(rejected(sizes), "mismatched auxiliary gain sizes must be rejected");
    auto body = Fingers();
    body.names = {"finger_a", "joint_b"};
    Check(rejected(body), "a body actuator must not be listed as auxiliary");
}

}  // namespace

int main(int argc, char **argv) {
    if (argc != 2) {
        std::cerr << "usage: test_mujoco_auxiliary_actuators <tests directory>" << std::endl;
        return 2;
    }
    try {
        TestResetAndTracking(argv[1]);
        TestModelWithoutAuxiliary(argv[1]);
        TestRejectedConfigurations(argv[1]);
    } catch (const std::exception &error) {
        std::cerr << "FAILED: " << error.what() << std::endl;
        return 1;
    }
    std::cout << "auxiliary actuator tests passed" << std::endl;
    return 0;
}
