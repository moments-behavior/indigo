#include "robot_primitives.h"
#include "robot_base.h"

static double above_arena_j[6] = {-1.4784882704364222, -1.4564135831645508, -1.3549933433532715, -1.900963922540182, 1.5698461532592773, 0.07291722297668457};
static double above_arena_tcp[6] = {-0.11923967663343167, -0.6038857139939887, 0.8587092326066262, 0.03116446178699657, -3.1414255610877717, 5.4721393488575565e-05};
static double out_of_camera_j[6] = {0.39556360244750977, -1.7887522182860316, -0.16179800033569336, -1.654752870599264, -0.1336286703692835, -0.3313959280597132};
static double out_of_camera_tcp[6] = {0.4659405959492545, -0.11822489548604821, 1.4235970963343239, 0.983483347595748, -1.6618163551764011, 1.9846161648157994};
static double out_of_camera_left_j[6] = {-1.960731331502096, -2.0644575558104457, 0.45750219026674444, -1.6547571621336878, -0.1336734930621546, -0.33143550554384404};
static double out_of_camera_left_tcp[6] = {-0.38526563540433073, -0.17874544439624024, 1.410993848749974, -1.1560803223072715, -1.0641689998178403, 0.4691507235384074};
static double clear_off_shelf_j[6] = {0.1702866554260254, -1.6165830097594203, -0.871924877166748, -2.2221275768675746, 1.5681209564208984, -0.8813431898700159};
static double clear_off_shelf_tcp[6] = {0.6230085369259406, -0.06987777070668345, 1.0243170331168634, 3.035680637918934, -0.8049897476367348, 0.005334740899866166};

static double out_of_camera_low_j[6] = {-2.73414117494692, -0.6638696950725098, -2.0104260444641113, -2.061733385125631, 1.5940773487091064, -1.2271245161639612};
static double out_of_camera_low_tcp[6] = {-0.1936711173817483, 0.09753491222739162, 0.45202619507830255, -0.09796980156964033, 3.1100134771883448, -0.01925119606879251};

static double above_ramp_high_j[6] = {-3.356523577366964, -1.252788857822754, -2.401075839996338, -1.090951756840088, 1.5763905048370361, -1.8488777319537562};
static double above_ramp_high_tcp[6] = {-0.36829747467523344, 0.25725994087971105, 0.11788926912773004, -0.09791205513363772, 3.10996285969568, -0.019268017557725576};

static double ramp_floor_j[6] = {-3.3521013895617884, -2.227917333642477, -2.6246933937072754, 0.1399342256733398, 1.571462869644165, -1.8435452620135706};
static double ramp_floor_tcp[6] = {-0.3682879396141603, 0.25727281198074253, -0.2609432346796412, -0.09795307260257677, 3.1400548461526236, 3.9332539017258435e-05};

static double ramp_shelf_tcp[3][6] = {
    {0.5703521713346591, 0.2568950997864926, 1.010907787848643, 3.141519, 0.0, 0.0},
    {0.5703521713346591, 0.2568950997864926, 1.010907787848643, 3.141519, 0.0, 0.0},
    {0.5724182529579154, 0.25564019454460146, 1.007907787848643, 3.14159, 0.0, 0.0}
};

static double ball_tcp[3][6] = {
    {-0.781477772372435, 0.4169685114219249, 0.8527053704825309, -2.2395057195846095, 0.011826534513307826, 0.049843992935664945},
    {-0.781477772372435, 0.4169685114219249, 0.8527053704825309, -2.2395057195846095, 0.011826534513307826, 0.049843992935664945},
    {-0.781477772372435, 0.4169685114219249, 0.8527053704825309, -2.2395057195846095, 0.011826534513307826, 0.049843992935664945}
};

static double ball_to_dispenser_tcp[6] = {0.0, -0.01206919,  0.05445303, 0.0, 0.0, 0.0};

// todo, make this part of curriculum, recalibrate grimlock 
static double drop_ball_tcp[3][6] = {
    {-0.24649784220928028, -0.6780627286027529, 0.155, 0.00014979447332055936, -3.14157138791493, -0.00012628180956507655},
    {-0.24649784220928028, -0.6780627286027529, 0.155, 0.00014979447332055936, -3.14157138791493, -0.00012628180956507655},
    {0.14012911977911227, -0.5821583612758228, 0.155, 0.00014979447332055936, -3.14157138791493, -0.00012628180956507655}
};

static f32 robot_speed = 0.8;
static f32 robot_acc = 0.8; 


void robot_work(RobotData* robot, int robot_idx, double* joint_position, double* gripper_velocity, RobotTCP* robot_tcp) 
{   

    const char* work_ip;
    if (robot->robot_state.offline_mode) {
        work_ip = robot->offline_ip;
    } else {
        work_ip = robot->ip;
    }

    RTDEControlInterface robot_control(work_ip);
    RTDEReceiveInterface robot_receive(work_ip);
    RobotGripper gripper(work_ip, 63352, true, &joint_position[6], gripper_velocity, robot->robot_state.offline_mode);

    double current_ramp_tcp[6];
    tcp_from(&robot_control, current_ramp_tcp, above_arena_tcp, &robot_tcp->ramp_tcp, &robot_tcp->ramp_rz);
    current_ramp_tcp[2] = 0.329047;

    std::thread virtual_robot_thread = std::thread(&sync_virtual_robot_thread, &robot_receive, &gripper, joint_position, robot);
    while (robot->robot_state.activate) {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
        while (!robot->queue->empty()){
            int action = robot->queue->pop();
            if (action == OpenGripper) {
                gripper.move(140);
            }
            if (action == CloseGripper) {
                gripper.close();
            }
            if (action == StopJ) {
                robot_control.stopJ(1.0);
            }
            if (action == GrabBall) {
                grab_ball(&robot_control, &gripper, &robot->robot_state, out_of_camera_left_j, ball_to_dispenser_tcp, ball_tcp[robot_idx], above_arena_j, robot_speed, robot_acc);
            }
            if (action == GiveBall) {
                give_ball(&robot_control, &gripper, &robot->robot_state, drop_ball_tcp[robot_idx], robot_speed, robot_acc);
            }
            if (action == DropBall) {
                std::vector<double> current_tcp_pos = robot_receive.getActualTCPPose();
                double current_tcp_array[6];
                std::copy(current_tcp_pos.begin(), current_tcp_pos.end(), current_tcp_array);
                drop_ball(&robot_control, &gripper, &robot->robot_state, current_tcp_array, above_arena_j, robot_speed, robot_acc);
            }
            if (action == GrabRampFloor) {
                grab_ramp_floor(&robot_control, &gripper, &robot->robot_state, out_of_camera_low_j, above_ramp_high_j, ramp_floor_tcp, above_arena_j, robot_speed, robot_acc);
            }
            if (action == GrabRampShelf) {
                grab_ramp_shelf(&robot_control, &gripper, &robot->robot_state, out_of_camera_j, ramp_shelf_tcp[robot_idx], clear_off_shelf_tcp, above_arena_j, robot_speed, robot_acc);
            }
            if (action == PlaceRampAt) {
                place_ramp_at(&robot_control, &gripper, &robot->robot_state, robot_tcp, current_ramp_tcp, out_of_camera_left_j, above_arena_j, above_arena_tcp, robot_speed, robot_acc);
            }
            if (action == ReplaceObject) {
                replace_object(&robot_control, &gripper, &robot->robot_state, robot_tcp, current_ramp_tcp, out_of_camera_left_j, above_arena_j, above_arena_tcp, robot_speed, robot_acc);
            }
            if (action == UpdateRampTcp) {
                tcp_from(&robot_control, current_ramp_tcp, above_arena_tcp, &robot_tcp->ramp_tcp, &robot_tcp->ramp_rz);
                current_ramp_tcp[2] = 0.329047;
            }
            if (action == PutRampShelf) {
                pick_up_ramp(&robot_control, &gripper, &robot->robot_state, above_arena_j, current_ramp_tcp, robot_speed, robot_acc);
                put_ramp_shelf(&robot_control, &gripper, &robot->robot_state, out_of_camera_j, ramp_shelf_tcp[robot_idx], clear_off_shelf_j, above_arena_j, robot_speed, robot_acc);
            }
            if (action == GetPose) {
                get_pose(&robot_receive, robot->rotation_matrix, robot->tvec);
            }
        }
    }
    robot_control.stopScript();
    virtual_robot_thread.join();
    printf("Robot thread exit\n");
}