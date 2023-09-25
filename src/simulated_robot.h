#include "robot_control.h"

void simulated_robot_process(const char* ip, ControlState* control_state, TSQueue<int>* queue, vec3* robot_tcp_pos, float* robot_tcp_rz, vec3* robot_ball_tcp, double* joint_position)
{
    RTDEControlInterface robot_control(ip);
    RTDEReceiveInterface robot_receive(ip);

    std::vector<double> above_arena_j = {-1.4784882704364222, -1.4564135831645508, -1.3549933433532715, -1.900963922540182, 1.5698461532592773, 0.07291722297668457};
    std::vector<double> above_arena_tcp = {-0.11923967663343167, -0.6038857139939887, 0.8587092326066262, 0.03116446178699657, -3.1414255610877717, 5.4721393488575565e-05};
    std::vector<double> out_of_camera_j_left = {-1.960731331502096, -2.0644575558104457, 0.45750219026674444, -1.6547571621336878, -0.1336734930621546, -0.33143550554384404};
    std::vector<double> out_of_camera_j = {0.39556360244750977, -1.7887522182860316, -0.16179800033569336, -1.654752870599264, -0.1336286703692835, -0.3313959280597132};
    std::vector<double> out_of_camera_tcp = {0.4659405959492545, -0.11822489548604821, 1.4235970963343239, 0.983483347595748, -1.6618163551764011, 1.9846161648157994};
    std::vector<double> out_of_camera_tcp_left = {-0.38526563540433073, -0.17874544439624024, 1.410993848749974, -1.1560803223072715, -1.0641689998178403, 0.4691507235384074};

    std::vector<double> ramp_shelf = {0.5703521713346591, 0.2568950997864926, 1.010907787848643, 3.141519, 0.0, 0.0};
    std::vector<double> clear_off_shelf_tcp = {0.6230085369259406, -0.06987777070668345, 1.0243170331168634, 3.035680637918934, -0.8049897476367348, 0.005334740899866166};
    std::vector<double> clear_off_shelf_j = {0.1702866554260254, -1.6165830097594203, -0.871924877166748, -2.2221275768675746, 1.5681209564208984, -0.8813431898700159};
    std::vector<double> current_ramp_tcp;

    f32 robot_speed = 1.1;
    f32 robot_acc = 1.1;

    while (control_state->activate) {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));

        while (!queue->empty()){
            int action = queue->pop();  
            control_state->last_action = action;

            if (action == GoHome) {
                robot_control.moveJ(out_of_camera_j, 0.8, 0.6, true);  
            }

            if (action == GoHomeLeft) {
                robot_control.moveJ(out_of_camera_j_left, 0.8, 0.6, true);  
            }

            if (action == GoAboveArena) {
                robot_control.moveJ(above_arena_j, 0.8, 0.6, true);  
            }

            if (action == SyncRTDE) {
                std::vector<double> current_pos = robot_receive.getActualQ();
                for (int i=0; i < current_pos.size(); i++) {
                    std::cout << current_pos[i] << ' ' << std::endl;
                    joint_position[i] = current_pos[i];
                }
            }
        }
    }

    robot_control.stopScript();
    printf("Robot thread exit\n");
}
