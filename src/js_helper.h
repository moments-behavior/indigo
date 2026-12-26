#ifndef JSHELPER
#define JSHELPER

#include <string>
#include <fcntl.h>
#include <stdio.h>
#include <unistd.h>
#ifdef __linux__
#include <linux/joystick.h>
#include <sys/ioctl.h>
#else
// No joystick support outside Linux: the same event struct, and functions that report "not connected".
#include <cstdint>
struct js_event { uint32_t time; int16_t value; uint8_t type; uint8_t number; };
#endif

// joystick events
#define JS_EVENT_BUTTON         0x01    /* button pressed/released */
#define JS_EVENT_AXIS           0x02    /* joystick moved */
#define JS_EVENT_INIT           0x80    /* initial state of device */
#define JS_PORT                 "/dev/input/js0"
#define JS_BTN_NULL             -1
#define JS_BTN_A                0
#define JS_BTN_B                1
#define JS_BTN_X                2
#define JS_BTN_Y                3
#define JS_BTN_LB               4
#define JS_BTN_RB               5

struct JoystickState {
    bool is_enabled = false;
    bool is_connected = false;
    bool evt_queued = false;
    int port_fd;
    int btn_id  = JS_BTN_NULL;
    struct js_event evt;
    struct js_event prev_event;
    std::string evt_name ="no_event";
    bool show_button_events = false;

};

#ifndef __linux__
void init_joystick(JoystickState *js) {
    js->is_connected = false;
    js->evt_name = "last event: joystick not supported on this platform";
}
void ping_joystick(JoystickState *js) { init_joystick(js); }
void poll_joystick(JoystickState *js) {}
#else
void init_joystick(JoystickState* js)
{
    
    if(!js->is_connected)
    {
        js->port_fd = open(JS_PORT,O_NONBLOCK);
        if (js->port_fd == -1)
            perror("Could not open joystick\n");
        if (js->port_fd == -1)  {
            js->is_connected = false;
            js->evt_name = "last event: no connection";
        }
        else    {
            js->is_connected = true;
            js->evt_name = "last event: connected";
        }
    }
};

void ping_joystick(JoystickState* js)
{
    uint8_t n_buttons;
    if(js->is_connected) {
        if(ioctl(js->port_fd, JSIOCGBUTTONS, &n_buttons)<0) {
            js->is_connected = false;
            init_joystick(js);
        }        
    }
    else    {
        init_joystick(js);
    }    
}

void poll_joystick(JoystickState* js)
{
    while (read (js->port_fd, &js->evt, sizeof(js->evt)) > 0) {
        if(js->evt_queued == false && js->evt.type == JS_EVENT_BUTTON && js->evt.value == 1) {

            switch (js->evt.number) {
                case JS_BTN_A:
                    js->btn_id = JS_BTN_A;
                    break;
                
                case JS_BTN_B:
                    js->btn_id = JS_BTN_B;
                    break;
                
                case JS_BTN_X:
                    js->btn_id = JS_BTN_X;
                    break;
                
                case JS_BTN_Y:
                    js->btn_id = JS_BTN_Y;
                    break;

                case JS_BTN_LB:
                    js->btn_id = JS_BTN_LB;
                    break;

                case JS_BTN_RB:
                    js->btn_id = JS_BTN_RB;
                    break;

                default:
                    js->btn_id = JS_BTN_NULL;
                    break;
            }
            js->evt_queued = true;
                    
        }
    }
};
#endif // __linux__

#endif