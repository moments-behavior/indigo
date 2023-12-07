#ifndef SHELTERBASE
#define SHELTERBASE
#include "utility.h"
#include <iostream>
#include <string>
#include "math.h"
#include <iostream>
#include <fcntl.h>
#include <termios.h>
#include <unistd.h>

#include <linux/joystick.h>

// joystick events
#define JS_EVENT_BUTTON         0x01    /* button pressed/released */
#define JS_EVENT_AXIS           0x02    /* joystick moved */
#define JS_EVENT_INIT           0x80    /* initial state of device */

#define TEENSY_PORT "/dev/ttyACM0"
#define TEENSY_BAUD 115200
using namespace std::chrono;


struct ShelterState {
    bool activate = false;
    bool stop = false;
    bool door_open = true;
    bool is_calib_mode = false;
    int num_rewards = 0;
    int reward_multipliers[3] = {2, 3, 5};
    int test_delay_input_ms = 120;
    int calibrated_delay_input_ms = 150;
};


enum ShelterPrimitives {
    GiveReward,
    GiveReward_Mult1,
    GiveReward_Mult2,
    GiveReward_Mult3,
    OpenDoor,
    CloseDoor,
    ToggleDoor,
    FlushPorts,
    OpenPorts,
    ClosePorts,
    Calibrate, 
    EndCalib, 
    UpdateDelayValue, 
    TestDelayValue,
    UpdateRewardMult1,
    UpdateRewardMult2,
    UpdateRewardMult3

};

static const char *ShelterPrimitivesStr[] = {   "GiveReward",
                                                "GiveReward_Mult1", 
                                                "GiveReward_Mult2",
                                                "GiveReward_Mult3",
                                                "OpenDoor",
                                                "CloseDoor",
                                                "ToggleDoor",
                                                "FlushPorts",
                                                "OpenPorts",
                                                "ClosePorts",
                                                "Calibrate", 
                                                "EndCalib", 
                                                "UpdateDelayValue", 
                                                "TestDelayValue",
                                                "UpdateRewardMult1",
                                                "UpdateRewardMult2",
                                                "UpdateRewardMult3"
                                            };



#endif
