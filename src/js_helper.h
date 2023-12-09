#ifndef JSHELPER
#define JSHELPER

#include <linux/joystick.h>
#include <string>

// joystick events
#define JS_EVENT_BUTTON         0x01    /* button pressed/released */
#define JS_EVENT_AXIS           0x02    /* joystick moved */
#define JS_EVENT_INIT           0x80    /* initial state of device */
#define JS_PORT                 "/dev/input/js0"

struct JoystickState {
    bool is_connected = false;
    int port_fd;
    struct js_event new_evt;
    struct js_event prev_event;
    std::string evt_name ="no_event";

};

#endif