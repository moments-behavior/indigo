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
    int num_rewards = 0;
};


enum ShelterPrimitives {
    GiveReward,OpenDoor,CloseDoor,ToggleDoor,FlushPorts,OpenPorts,ClosePorts
};

static const char *ShelterPrimitivesStr[] = {"GiveReward","OpenDoor","CloseDoor","ToggleDoor","FlushPorts"};



#endif
