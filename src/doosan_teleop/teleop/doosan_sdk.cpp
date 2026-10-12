// The official Doosan DRFL library performs FK/IK against a controller.
// This narrow C ABI lets the Python worker use it without a system ROS install.
#include "DRFLEx.h"

#include <atomic>
#include <chrono>
#include <cmath>
#include <memory>
#include <new>
#include <thread>

using DRAFramework::CDRFLEx;

namespace {
std::atomic<bool> virtual_access_granted{false};

void on_virtual_access(const MONITORING_ACCESS_CONTROL access) {
    if (access == MONITORING_ACCESS_CONTROL_GRANT) virtual_access_granted = true;
    if (access == MONITORING_ACCESS_CONTROL_LOSS) virtual_access_granted = false;
}

bool copy_six(const double* source, float* destination) {
    if (!source || !destination) return false;
    for (int index = 0; index < 6; ++index) {
        if (!std::isfinite(source[index])) return false;
        destination[index] = static_cast<float>(source[index]);
    }
    return true;
}

bool copy_result(const float* source, double* destination) {
    if (!source || !destination) return false;
    for (int index = 0; index < 6; ++index) {
        if (!std::isfinite(source[index])) return false;
        destination[index] = source[index];
    }
    return true;
}
}  // namespace

extern "C" {
void* doosan_open(const char* host, unsigned int port) {
    if (!host || port == 0 || port > 65535) return nullptr;
    try {
        std::unique_ptr<CDRFLEx> controller(new (std::nothrow) CDRFLEx());
        if (!controller) return nullptr;
        if (!controller->open_connection(host, port)) return nullptr;
        return controller.release();
    } catch (...) {
        return nullptr;
    }
}

void doosan_close(void* handle) {
    if (!handle) return;
    auto* controller = static_cast<CDRFLEx*>(handle);
    controller->close_connection();
    delete controller;
}

int doosan_prepare_virtual(void* handle) {
    if (!handle) return 0;
    try {
        auto* controller = static_cast<CDRFLEx*>(handle);
        virtual_access_granted = false;
        controller->set_on_monitoring_access_control(on_virtual_access);
        for (int attempt = 0; attempt < 30; ++attempt) {
            if (!virtual_access_granted) {
                controller->manage_access_control(MANAGE_ACCESS_CONTROL_FORCE_REQUEST);
            } else {
                const auto state = controller->get_robot_state();
                if (state == STATE_STANDBY) return 1;
                if (state == STATE_SAFE_OFF) controller->set_robot_control(CONTROL_SERVO_ON);
            }
            std::this_thread::sleep_for(std::chrono::seconds(1));
        }
    } catch (...) {
        return 0;
    }
    return 0;
}

int doosan_fk(void* handle, const double* joints, double* result) {
    if (!handle) return 0;
    float input[6];
    if (!copy_six(joints, input)) return 0;
    try {
        auto* answer = static_cast<CDRFLEx*>(handle)->fkin(input);
        return answer && copy_result(answer->_fPosition, result);
    } catch (...) {
        return 0;
    }
}

int doosan_ik(void* handle, const double* pose, const double* current_joints, double* result) {
    if (!handle) return 0;
    float input[6];
    float current[6];
    if (!copy_six(pose, input) || !copy_six(current_joints, current)) return 0;
    auto* controller = static_cast<CDRFLEx*>(handle);
    try {
        const auto solution_space = controller->get_solution_space(current);
        if (solution_space > 7) return 0;
        auto* answer = controller->ikin(input, solution_space);
        return answer && copy_result(answer->_fPosition, result);
    } catch (...) {
        return 0;
    }
}
}
