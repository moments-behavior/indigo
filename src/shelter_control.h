#ifndef SHELTERCONTROLLER
#define SHELTERCONTROLLER
#include "utility.h"
#include <iostream>
#include <string>
#include "math.h"
#include <iostream>
#include <fcntl.h>
#include <termios.h>
#include <unistd.h>


using namespace std::chrono;

struct ShelterState {
    bool activate = false;
    bool stop = false;
    bool door_open = true;
    bool is_calib_mode = false;
    int num_rewards = 0;
    int calib_delay_input_ms = 100;
    int updated_calib_value = 125;
};


enum ShelterPrimitives {
    GiveReward,
    OpenDoor,
    CloseDoor,
    ToggleDoor,
    FlushPorts,
    OpenPorts,
    ClosePorts,
    Calibrate, 
    EndCalib, 
    UpdateDelayValue, 
    TestDelayValue
};

static const char *ShelterPrimitivesStr[] = {   "GiveReward",
                                                "OpenDoor",
                                                "CloseDoor",
                                                "ToggleDoor",
                                                "FlushPorts",
                                                "OpenPorts",
                                                "ClosePorts",
                                                "Calibrate", 
                                                "EndCalib", 
                                                "UpdateDelayValue", 
                                                "TestDelayValue"};



#endif
