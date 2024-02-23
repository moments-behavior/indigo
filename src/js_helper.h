#ifndef JSHELPER
#define JSHELPER

#include <linux/joystick.h>
#include <string>

// joystick events
#define JS_EVENT_BUTTON         0x01    /* button pressed/released */
#define JS_EVENT_AXIS           0x02    /* joystick moved */
#define JS_EVENT_INIT           0x80    /* initial state of device */
#define JS_PORT                 "/dev/input/js0"
#define JS_BTN_A                0
#define JS_BTN_B                1
#define JS_BTN_X                2
#define JS_BTN_Y                3

struct JoystickState {
    bool is_connected = false;
    bool evt_queued = false;
    int port_fd;
    struct js_event evt;
    struct js_event prev_event;
    std::string evt_name ="no_event";
    bool show_button_events = false;

};

void init_joystick(JoystickState* js)
{
    if(!js->is_connected)
    {
        js->port_fd = open(JS_PORT,O_NONBLOCK);
        if (js->port_fd == -1)
        {
            std::cout << "Joystick not connected" << std::endl;
            js->is_connected = false;
            js->evt_name = "last event: no connection";
        }
        else
        {
            std::cout << "Joystick connected" << std::endl;
            js->is_connected = true;
            js->evt_name = "last event: connected";
        }
    }
};

void poll_joystick(JoystickState* js)
{
    while (read (js->port_fd, &js->evt, sizeof(js->evt)) > 0) {
        if(js->evt_queued == false && js->evt.type == JS_EVENT_BUTTON ) {
            switch (js->evt.number) {
                case 0:
                    if(js->evt.value == JS_BTN_A)    {
                        if(js->show_button_events) {                        
                            js->evt_name = "last event: BTN_A" ;
                        }
                        js->evt_queued = true;
                    } 
                    break;
                
                case 1:
                    if(js->evt.value == JS_BTN_B)   {
                        if(js->show_button_events) {                        
                            js->evt_name = "last event: BTN_B" ;
                        }
                        js->evt_queued = true;
                    }
                    break;
                
                default:
                    break;
            }
        }
    }
};

#endif