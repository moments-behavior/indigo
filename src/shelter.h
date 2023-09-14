#include "shelter_control.h"

void shelter_process(ShelterState* shelter_state,TSQueue<int>* queue)
{

    const char ch_GIVE_REWARD   = 'a';
    const char ch_OPEN_DOOR     = 'b';
    const char ch_CLOSE_DOOR    = 'c';
    const char ch_TOGGLE_DOOR   = 'd';
    const char ch_FLUSH_PORTS   = 'e';
    const char ch_OPEN_PORTS   = 'f';
    const char ch_CLOSE_PORTS   = 'g';



    int serialPort = open("/dev/ttyACM0", O_WRONLY);
    if (serialPort < 0) {
        std::cerr << "Error opening serial port\n";                                
    }    
    // Configure the serial port
    struct termios serialParams;
    tcgetattr(serialPort, &serialParams);
    cfsetispeed(&serialParams, 115200); // Set input baud rate
    cfsetospeed(&serialParams, 115200); // Set output baud rate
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
                // if (!shelter_state->stop ) {
                    
                //     if(!shelter_state->door_open)
                //     {                        
                //         ssize_t bytesWritten = write(serialPort, &ch_OPEN_DOOR, 1);
                //         shelter_state->door_open = true;
                //     }
                //     else
                //     {                        
                //         ssize_t bytesWritten = write(serialPort, &ch_CLOSE_DOOR, 1);
                //         shelter_state->door_open = false;
                //     }
                // }
            }

        }

    }

    close(serialPort);
    std::cout << "Shelter process stopped" << std::endl;

    

}