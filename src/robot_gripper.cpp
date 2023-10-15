#include "robot_gripper.h"
#include <iostream>

int gripper_unnormalized(f32 x)
{
    f32 y = (140.0f - x) * 255.0f / 140.0f;
    return y;
}

RobotGripper::RobotGripper(const char* ip, int port_num, bool verbose, double* mujoco_actuator, double* mujoco_actuator_velocity, bool offline_mode): m_offline_mode(offline_mode), virtual_gripper(mujoco_actuator), virtual_gripper_velocity(mujoco_actuator_velocity)
{
    if (m_offline_mode) {
        f32 new_pos = gripper_unnormalized(70);
        *virtual_gripper = new_pos;
    } else {
        gripper = new RobotiqGripper(ip, 63352, true);
        gripper->connect();
        // Test emergency release functionality
        if (!gripper->isActive())
        {
            gripper->emergencyRelease(RobotiqGripper::OPEN);
        }
        std::cout << "Fault status: 0x" << std::hex << gripper->faultStatus() << std::dec << std::endl;
        std::cout << "activating gripper" << std::endl;
        gripper->activate();
        gripper->setUnit(RobotiqGripper::POSITION, RobotiqGripper::UNIT_MM);
        gripper->setUnit(RobotiqGripper::SPEED, RobotiqGripper::UNIT_NORMALIZED);
        gripper->setUnit(RobotiqGripper::FORCE, RobotiqGripper::UNIT_NORMALIZED);

        gripper->setPositionRange_mm(140);
        std::cout << "OpenPosition: " << gripper->getOpenPosition() << "  ClosedPosition: " << gripper->getClosedPosition()
                << std::endl;
        // We preset force and and speed so we don't need to pass it to the following move functions
        gripper->setForce(0.05);
        gripper->setSpeed(0.9);
        gripper->move(70);
    }
}


void RobotGripper::move(f32 pos)
{
    if (m_offline_mode) {
        f32 new_pos = gripper_unnormalized(pos);
        *virtual_gripper = new_pos;
    } else {
        gripper->move(pos);
    }
}

void RobotGripper::close()
{
    if (m_offline_mode) {
        f32 new_pos = gripper_unnormalized(0);
        *virtual_gripper = new_pos;
    } else {
        gripper->move(0);
    }
}

void RobotGripper::close_async(ControlState* control_state)
{
    // gripper close
    if (m_offline_mode) {
        f32 new_pos = gripper_unnormalized(0);
        *virtual_gripper = new_pos;
        do {
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
            std::cout << *virtual_gripper_velocity << std::endl;
        } while(std::abs(*virtual_gripper_velocity) > 10e-05); 
    } else {
        gripper_close_async(gripper, control_state);
    }
}


void RobotGripper::open_sync(ControlState* control_state, int open_mm)
{
    // gripper close
    if (m_offline_mode) { 
        f32 new_pos = gripper_unnormalized(open_mm);
        *virtual_gripper = new_pos;
        do {
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
            std::cout << *virtual_gripper_velocity << std::endl;
        } while(std::abs(*virtual_gripper_velocity) < 10e-04);
    } else {
        gripper_open_sync(gripper, control_state, open_mm);
    }
}


f32 RobotGripper::getCurrentPosition()
{
    if (!m_offline_mode) {
        f32 pos = gripper->getCurrentPosition();
        return gripper_unnormalized(pos);
    }
}
