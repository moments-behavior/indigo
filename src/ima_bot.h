#include "robot_control.h"


void ima_robot_process(const char* ip, ControlState* control_state, TSQueue<int>* queue, vec3* robot_tcp_pos, float* robot_tcp_rz) 
{    
    RTDEControlInterface robot_control(ip);
    RTDEReceiveInterface robot_receive(ip);
    RobotiqGripper gripper(ip, 63352, true);
    gripper.connect();
    // Test emergency release functionality
    if (!gripper.isActive())
    {
        gripper.emergencyRelease(RobotiqGripper::OPEN);
    }
    std::cout << "Fault status: 0x" << std::hex << gripper.faultStatus() << std::dec << std::endl;
    std::cout << "activating gripper" << std::endl;
    gripper.activate();
    gripper.setUnit(RobotiqGripper::POSITION, RobotiqGripper::UNIT_MM);
    gripper.setUnit(RobotiqGripper::SPEED, RobotiqGripper::UNIT_NORMALIZED);
    gripper.setUnit(RobotiqGripper::FORCE, RobotiqGripper::UNIT_NORMALIZED);

    gripper.setPositionRange_mm(140);
    std::cout << "OpenPosition: " << gripper.getOpenPosition() << "  ClosedPosition: " << gripper.getClosedPosition()
            << std::endl;
    // We preset force and and speed so we don't need to pass it to the following move functions
    gripper.setForce(0.3);
    gripper.setSpeed(0.5);
    gripper.move(70);

    // defining joint and tcp value vectors
    std::vector<double> home_j = {-1.960731331502096, -2.0644575558104457, 0.45750219026674444, -1.6547571621336878, -0.1336734930621546, -0.33143550554384404};    
    std::vector<double> table_mid_j = {-1.960731331502096, -2.0644575558104457, 0.45750219026674444, -1.6547571621336878, -0.1336734930621546, -0.33143550554384404};        

    while (control_state->activate) {

        std::this_thread::sleep_for(std::chrono::milliseconds(10));

        while (!queue->empty()) 
        {
            int action = queue->pop();   
            
            switch(action)
            {
                case GoHome:                
                    if (!control_state->stop) 
                    {
                        moveJ_async(&robot_control, control_state, home_j, 1.2, 1.0);
                    }
                    break;         

                case GoTableMid:                
                    if (!control_state->stop) 
                    {
                        moveJ_async(&robot_control, control_state, home_j, 1.2, 1.0);
                    }
                    break;            

                case GetPoseJ:                
                    get_pos_joints(&robot_receive, control_state->joint_psn);                
                    break;

                case GetPoseP:
                    get_pos_joints(&robot_receive, control_state->joint_psn);
                    break;
                
                case OpenGripper:                
                    gripper.move(70);
                    break;
                

                case CloseGripper:
                    gripper.close();
                    break;


            }

            

        }
    }
    
    robot_control.stopScript();
    printf("Robot thread exit\n");
}
