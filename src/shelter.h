#include "shelter_control.h"

void shelter_process(ShelterState* shelter_state,TSQueue<int>* queue)
{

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
                    std::string message = "give_reward";
                    ssize_t bytesWritten = write(serialPort, message.c_str(), message.length());
                }
            }

            if (action == FlushPorts)
            {
                if (!shelter_state->stop) {
                    std::string message = "flush_ports";
                    ssize_t bytesWritten = write(serialPort, message.c_str(), message.length());
                }
            }

            if (action == OpenDoor)
            {
                if (!shelter_state->stop) {
                    std::string message = "open_door";                    
                    ssize_t bytesWritten = write(serialPort, message.c_str(), message.length());
                    shelter_state->door_open = true;
                }
            }

            if (action == CloseDoor)
            {
                if (!shelter_state->stop) {
                    std::string message = "close_door";
                    ssize_t bytesWritten = write(serialPort, message.c_str(), message.length());
                    shelter_state->door_open = false;
                }
            }

            if (action == ToggleDoor)
            {
                if (!shelter_state->stop ) {
                    
                    if(!shelter_state->door_open)
                    {
                        std::string message = "open_door";
                        ssize_t bytesWritten = write(serialPort, message.c_str(), message.length());
                        shelter_state->door_open = true;
                    }
                    else
                    {
                        std::string message = "close_door";
                        ssize_t bytesWritten = write(serialPort, message.c_str(), message.length());
                        shelter_state->door_open = false;
                    }
                }
            }

        }

    }

    close(serialPort);
    std::cout << "Shelter process stopped" << std::endl;

    

}