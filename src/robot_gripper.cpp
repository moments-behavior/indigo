#include "robot_gripper.h"
#include <iostream>

int RobotGripper::gripper_unnormalized(f32 x) {
    f32 y = (open_pos - x) * 255.0f / (open_pos - close_pos);
    return y;
}

RobotGripper::RobotGripper(std::string ip, int port_num, bool verbose,
                           double *mujoco_actuator,
                           double *mujoco_actuator_velocity, bool offline_mode,
                           bool activate)
    : m_offline_mode(offline_mode), virtual_gripper(mujoco_actuator),
      virtual_gripper_velocity(mujoco_actuator_velocity) {
    if (m_offline_mode) {
        this->open_pos = 140.0f;
        this->close_pos = 0.0f;
        f32 new_pos = gripper_unnormalized(70);
        *virtual_gripper = new_pos;
    } else {
        gripper = new RobotiqGripper(ip, 63352);
        gripper->connect();

        if (activate) {
            active();
            initialize();
        }
    }
}

void RobotGripper::active() {
    if (!m_offline_mode) {
        // Test emergency release functionality
        if (!gripper->isActive()) {
            gripper->emergencyRelease(RobotiqGripper::OPEN);
        }
        std::cout << "Fault status: 0x" << std::hex << gripper->faultStatus()
                  << std::dec << std::endl;
        std::cout << "activating gripper" << std::endl;
        gripper->activate(true);
    }
}

void RobotGripper::initialize() {
    if (!m_offline_mode) {
        gripper->setUnit(RobotiqGripper::POSITION, RobotiqGripper::UNIT_MM);
        gripper->setUnit(RobotiqGripper::SPEED,
                         RobotiqGripper::UNIT_NORMALIZED);
        gripper->setUnit(RobotiqGripper::FORCE,
                         RobotiqGripper::UNIT_NORMALIZED);

        gripper->autoCalibrate();
        gripper->setPositionRange_mm(140);
        this->open_pos = gripper->getOpenPosition();
        this->close_pos = gripper->getClosedPosition();

        // We preset force and and speed so we don't need to pass it to the
        // following move functions
        gripper->setForce(0.02);
        gripper->setSpeed(1);
        // gripper->move(70);
    }
}

void RobotGripper::set_speed(f32 speed) {
    if (!m_offline_mode) {
        gripper->setSpeed(speed);
    }
}

void RobotGripper::set_force(f32 force) {
    if (!m_offline_mode) {
        gripper->setForce(force);
    }
}

void RobotGripper::move(f32 pos) {
    if (m_offline_mode) {
        f32 new_pos = gripper_unnormalized(pos);
        *virtual_gripper = new_pos;
    } else {
        gripper->move(pos);
    }
}

void RobotGripper::close() {
    if (m_offline_mode) {
        f32 new_pos = gripper_unnormalized(0);
        *virtual_gripper = new_pos;
    } else {
        gripper->move(0);
    }
}

void RobotGripper::close_async(ControlState *control_state) {
    // gripper close
    if (m_offline_mode) {
        f32 new_pos = gripper_unnormalized(this->close_pos);
        *virtual_gripper = new_pos;
        do {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        } while (std::abs(*virtual_gripper_velocity) > 1e-04);
    } else {
        gripper_close_async(gripper, control_state);
    }
}

void RobotGripper::open_async(ControlState *control_state) {
    // gripper close
    if (m_offline_mode) {
        f32 new_pos = gripper_unnormalized(this->open_pos);
        *virtual_gripper = new_pos;
        do {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        } while (std::abs(*virtual_gripper_velocity) > 1e-04);
    } else {
        gripper_open_async(gripper, control_state);
    }
}

void RobotGripper::open_sync(ControlState *control_state, int open_mm) {
    // gripper close
    if (m_offline_mode) {
        f32 new_pos = gripper_unnormalized(open_mm);
        *virtual_gripper = new_pos;
        do {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        } while (std::abs(*virtual_gripper_velocity) > 1e-04);
    } else {
        gripper_open_sync(gripper, control_state, open_mm);
    }
}

f32 RobotGripper::get_position_from_robot() {
    f32 pos = gripper->getCurrentPosition();
    return gripper_unnormalized(pos);
}
