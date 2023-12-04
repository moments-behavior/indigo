#include "shelter_base.h"
#include <thread>

void shelter_process(ShelterState* shelter_state,TSQueue<int>* queue)
{

    // char place holders for functions
    const char ch_NULL          = '0';
    const char ch_GIVE_REWARD   = 'a';
    const char ch_OPEN_DOOR     = 'b';
    const char ch_CLOSE_DOOR    = 'c';
    const char ch_TOGGLE_DOOR   = 'd';
    const char ch_FLUSH_PORTS   = 'e';
    const char ch_OPEN_PORTS    = 'f';
    const char ch_CLOSE_PORTS   = 'g';
    const char ch_CALIB_MODE    = 'h';
    const char ch_UPDATE_VALVE_DELAY  = 'i';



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
              
            }


            // if (action == Calibrate)
            // {
            //     if (!shelter_state->stop) {
            //         ssize_t bytesWritten = write(serialPort, &ch_CALIB_MODE, 1);
            //     }
            //     std::this_thread::sleep_for(std::chrono::milliseconds(500));
            //     std::cout << "entering calibration mode" << std::endl;
            // }
            // if (action == EndCalib)
            // {

            //     std::ofstream teensy;
	        //     teensy.open( "/dev/ttyACM0");
	        //     teensy << 6666 << "\n";
	        //     teensy.close();   
            //     std::cout << "exiting calibration mode" << std::endl;             
            // }
            // if (action == TestDelayValue)
            // {
               
            //         std::ofstream teensy;
            //         teensy.open( "/dev/ttyACM0");
            //         std::cout << " testing delay : " << shelter_state->calib_delay_input_ms << std::endl;
            //         teensy << shelter_state->calib_delay_input_ms << "\n";
            //         teensy.close();
            // }
            // if (action == UpdateDelayValue)
            // {

            //     if (!shelter_state->stop) {
            //         ssize_t bytesWritten = write(serialPort, &ch_UPDATE_VALVE_DELAY, 1);
            //     }
            //     std::this_thread::sleep_for(std::chrono::milliseconds(500));
            //     std::cout << "about to update calibration value" << std::endl;

            //     std::ofstream teensy;
	        //     teensy.open( "/dev/ttyACM0");
            //     std::cout << " updating permanent delay to : " << shelter_state->updated_calib_value << std::endl;
	        //     teensy << shelter_state->updated_calib_value << "\n";
	        //     teensy.close();                
            // }


        }

    }

    close(serialPort);
    
    shelter_state->activate = false;
    std::cout << "Shelter process stopped" << std::endl;

    

}