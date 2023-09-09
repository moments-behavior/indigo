#include "robot_control.h"
#include <random>

std::random_device rd;
std::mt19937 e2(rd());

std::uniform_real_distribution<> dist_far_x(-0.4,-0.2);
std::uniform_real_distribution<> dist_far_y(-0.33-0.15,-0.33+0.15);
std::uniform_real_distribution<> dist_mid_x(-0.2,0.24);
std::uniform_real_distribution<> dist_mid_y(-0.33-0.1,-0.33+0.1);
std::uniform_real_distribution<> dist_near_x(0.24,0.336);
std::uniform_real_distribution<> dist_near_y(-0.57,-0.07);


void dan_robot_process(const char* ip, ControlState* control_state, TSQueue<int>* queue) 
{    

    std::cout << "robot thread started" << std::endl;

    RTDEControlInterface robot_control(ip);
    RTDEReceiveInterface robot_receive(ip);
    

    

    // gripper safety check?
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
    std::vector<double> target_j,target_tcp;
    std::vector<double> home_j = {-0.857821,-2.03225,1.74297,0.283105,1.03865,0.00598302};        
    std::vector<double> table_mid_j = {1.04454,-2.03225,1.74297,0.283105,1.03865,0.00598302};        
    std::vector<double> doorstep_j = {2.29238,-1.6347,1.45922,0.174618,2.28659,0.00283544};        

    while (control_state->activate)
    {

        std::this_thread::sleep_for(std::chrono::milliseconds(10));

        //query safety status        
        control_state->safety_status = robot_receive.getSafetyStatusBits();    
        if ( (control_state->safety_status != robot_receive.IS_NORMAL_MODE) &&
             (control_state->safety_status != robot_receive.IS_REDUCED_MODE))         
        {            
            control_state->activate = false;               
            std::cout << "robot NOT normal, trigerring thread exit" << std::endl;  
        }

        while ((!queue->empty()) && (control_state->activate)) 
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
                        // can simplify this into one move
                        moveJ_async(&robot_control, control_state, table_mid_j, 1.2, 1.0);
                        get_pos_tcp(&robot_receive, target_tcp);    
                        target_tcp.at(0) = 0.0196;
                        target_tcp.at(1) = -0.328;
                        moveJ_IK_async(&robot_control, control_state, target_tcp, 1.2, 1.0);

                        // update the center tcp and perimeter tcp
                        get_pos_tcp(&robot_receive, target_tcp);                         
                        control_state->tcp_center = target_tcp;
                        control_state->tcp_perimeter = target_tcp;
                    }
                    break;            

                case GoDoorStep:
                    if (!control_state->stop) 
                    {
                        moveJ_async(&robot_control, control_state, doorstep_j, 1.2, 1.0);
                    }
                    break;            
                
                case GoRandMid:
                    if (!control_state->stop)                     
                    {
                        // get current tcp
                        get_pos_tcp(&robot_receive, target_tcp);    
                        target_tcp.at(0) = dist_mid_x(e2);
                        target_tcp.at(1) = dist_mid_y(e2);
                        moveJ_IK_async(&robot_control, control_state, target_tcp, 1.2, 1.0);
                    }
                    break;
                
                case GoRandNear:
                    if (!control_state->stop)                     
                    {
                        // get current tcp
                        get_pos_tcp(&robot_receive, target_tcp);    
                        target_tcp.at(0) = dist_near_x(e2);
                        target_tcp.at(1) = dist_near_y(e2);
                        moveJ_IK_async(&robot_control, control_state, target_tcp, 1.2, 1.0);
                        get_pos_tcp(&robot_receive, control_state->tcp_center);    
                        
                    }
                    break;
                
                case GoRandFar:
                    if (!control_state->stop)                     
                    {
                        // get current tcp
                        get_pos_tcp(&robot_receive, target_tcp);    
                        target_tcp.at(0) = dist_far_x(e2);
                        target_tcp.at(1) = dist_far_y(e2);
                        moveJ_IK_async(&robot_control, control_state, target_tcp, 1.2, 1.0);

                       
                    }
                    break;

                case GoUp:
                    if (!control_state->stop)                     
                    {
                        // get current tcp
                        get_pos_tcp(&robot_receive, target_tcp);    
                        target_tcp.at(2) = target_tcp.at(2) + 0.05;                        
                        moveL_async(&robot_control, control_state, target_tcp, 1.2, 1.0);
                    }
                    break;
                
                case GoDown:
                    if (!control_state->stop)                     
                    {
                        // get current tcp
                        get_pos_tcp(&robot_receive, target_tcp);    
                        target_tcp.at(2) = target_tcp.at(2) - 0.05;                        
                        moveL_async(&robot_control, control_state, target_tcp, 1.2, 1.0);
                    }
                    break;

                case GoPerimeter:
                    if (!control_state->stop)                     
                    {
                        moveJ_IK_async(&robot_control, control_state, control_state->tcp_perimeter, 1.2, 1.0);
                    }
                    break;


                case ToggleTeachMode:
                    if (!control_state->stop)                     
                    {
                        toggle_teach_mode(&robot_control, control_state);
                    }
                    break;

                case GetPoseJ:                
                    get_pos_joints(&robot_receive, control_state);                
                    break;

                case GetPoseP:
                    get_pos_tcp(&robot_receive, control_state);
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
    robot_receive.disconnect();
    control_state->end_thread = true;         
    printf("Robot thread exit\n");
}
