#include <ur_rtde/rtde_control_interface.h>
#include <ur_rtde/rtde_receive_interface.h>

#include <chrono>
#include <thread>

using namespace ur_rtde;
using namespace std::chrono;

int main(int argc, char *argv[])
{
    RTDEControlInterface rtde_control("192.168.20.32");
    RTDEReceiveInterface rtde_receive("192.168.20.32");
    std::vector<double> init_p = rtde_receive.getActualTCPPose();
    std::cout << "init pose: ";
    for(int i=0; i < init_p.size(); i++)
    std::cout << init_p.at(i) << ' '; 
    std::cout << std::endl; 

    std::vector<double> relative_p = {0.0, 0.0, -0.1, 0, 0, 1.57};
    std::vector<double> new_pose;


    new_pose = rtde_control.poseTrans(init_p, relative_p);

    std::cout << "new pose: "; 
    for(int i=0; i < new_pose.size(); i++)
        std::cout << new_pose.at(i) << ' ';
    std::cout << std::endl; 

    rtde_control.moveL(new_pose, 0.8, 1.0, false);

    // Stop the RTDE control script
    rtde_control.stopScript();
    return 0;
}
