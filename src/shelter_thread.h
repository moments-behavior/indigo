#include "shelter_base.h"
#include <thread>

void shelter_process(ShelterState* shelter_state,TSQueue<int>* queue)
{

    // char place holders for functions
    const char ch_NULL                = '0';
    const char ch_GIVE_REWARD_MULT_1  = '1';
    const char ch_GIVE_REWARD_MULT_2  = '2';
    const char ch_GIVE_REWARD_MULT_3  = '3';
    const char ch_GIVE_REWARD         = 'a';
    const char ch_OPEN_DOOR           = 'b';
    const char ch_CLOSE_DOOR          = 'c';
    const char ch_TOGGLE_DOOR         = 'd';
    const char ch_FLUSH_PORTS         = 'e';
    const char ch_OPEN_PORTS          = 'f';
    const char ch_CLOSE_PORTS         = 'g';
    const char ch_TEST_VALVE_DELAY    = 'h';
    const char ch_UPDATE_VALVE_DELAY  = 'i';
    const char ch_UPDATE_REW_MULT_1   = 'j';
    const char ch_UPDATE_REW_MULT_2   = 'k';
    const char ch_UPDATE_REW_MULT_3   = 'l';



    int serialPort = open(TEENSY_PORT, O_WRONLY);
    if (serialPort < 0) 
    {
        std::cerr << "Error opening serial port\n";                                
        shelter_state->activate = false;
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
        return;
    }   
    else 
    {
        std::cout << "Serial port opened\n";
        shelter_state->activate = true;
        std::this_thread::sleep_for(std::chrono::milliseconds(1));        
    }

    
     

    // Configure the serial port
    struct termios serialParams;
    tcgetattr(serialPort, &serialParams);
    cfsetispeed(&serialParams, TEENSY_BAUD); // Set input baud rate
    cfsetospeed(&serialParams, TEENSY_BAUD); // Set output baud rate
    serialParams.c_cflag &= ~CSIZE;
    serialParams.c_cflag |= CS8;
    serialParams.c_cflag &= ~PARENB;
    serialParams.c_cflag &= ~CSTOPB;
    tcsetattr(serialPort, TCSANOW, &serialParams);



    while (shelter_state->activate) 
    {
        std::this_thread::sleep_for(std::chrono::milliseconds(1));

        while (!queue->empty()) 
        {
            int action = queue->pop();   
            
            if (action == GiveReward)
            {
                if (!shelter_state->stop) {                                        
                    ssize_t bytesWritten = write(serialPort, &ch_GIVE_REWARD, 1);
                    shelter_state->num_rewards++;
                    std::cout << "reward given :" << shelter_state->num_rewards << std::endl;
                }
            }

            if (action == GiveReward_Mult1)
            {
                if (!shelter_state->stop) {                                        
                    ssize_t bytesWritten = write(serialPort, &ch_GIVE_REWARD_MULT_1, 1);
                    shelter_state->num_rewards += shelter_state->reward_multiplier_list[0]; ;
                }
            }

            if (action == GiveReward_Mult2)
            {
                if (!shelter_state->stop) {                                        
                    ssize_t bytesWritten = write(serialPort, &ch_GIVE_REWARD_MULT_2, 1);
                    shelter_state->num_rewards += shelter_state->reward_multiplier_list[1];
                }
            }

            if (action == GiveReward_Mult3)
            {
                if (!shelter_state->stop) {                                        
                    ssize_t bytesWritten = write(serialPort, &ch_GIVE_REWARD_MULT_3, 1);
                    shelter_state->num_rewards += shelter_state->reward_multiplier_list[2];
                }
            }

            if (action == FlushPorts)
            {
                if (!shelter_state->stop) {
                    ssize_t bytesWritten = write(serialPort, &ch_FLUSH_PORTS, 1);
                }
            }

            if (action == OpenPorts)
            {
                if (!shelter_state->stop) {
                    ssize_t bytesWritten = write(serialPort, &ch_OPEN_PORTS, 1);
                }
            }

            if (action == ClosePorts)
            {
                if (!shelter_state->stop) {
                    ssize_t bytesWritten = write(serialPort, &ch_CLOSE_PORTS, 1);
                }
            }

            if (action == OpenDoor)
            {
                if (!shelter_state->stop) {                    
                    ssize_t bytesWritten = write(serialPort, &ch_OPEN_DOOR, 1);
                    shelter_state->door_open = true;
                }
            }

            if (action == CloseDoor)
            {
                if (!shelter_state->stop) {
                    ssize_t bytesWritten = write(serialPort, &ch_CLOSE_DOOR, 1);
                    shelter_state->door_open = false;
                }
            }
            
            if (action == ToggleDoor)
            {
                ssize_t bytesWritten = write(serialPort, &ch_TOGGLE_DOOR, 1);
                shelter_state->door_open = !shelter_state->door_open;
              
            }
                       
            if (action == TestDelayValue)
            {
                    if (!shelter_state->stop) {
                        ssize_t bytesWritten = write(serialPort, &ch_TEST_VALVE_DELAY, 1);
                    }
                    std::this_thread::sleep_for(std::chrono::milliseconds(500));
                    std::ofstream teensy;
                    teensy.open(TEENSY_PORT);
                    std::cout << " testing delay : " << shelter_state->test_delay_input_ms << std::endl;
                    teensy << shelter_state->test_delay_input_ms << "\n";
                    teensy.close();
            }
            
            if (action == UpdateDelayValue)
            {

                if (!shelter_state->stop) {
                    ssize_t bytesWritten = write(serialPort, &ch_UPDATE_VALVE_DELAY, 1);
                }
                std::this_thread::sleep_for(std::chrono::milliseconds(500));
                std::cout << "about to update calibration value" << std::endl;

                std::ofstream teensy;
	            teensy.open(TEENSY_PORT);
                std::cout << "updating permanent delay to : " << shelter_state->calibrated_delay_input_ms << std::endl;
	            teensy << shelter_state->calibrated_delay_input_ms << "\n";
	            teensy.close();                
            }


        }

    }

    close(serialPort);
    
    shelter_state->activate = false;
    std::cout << "Shelter process stopped" << std::endl;

    

}