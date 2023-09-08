#ifndef PERIPHERY
#define PERIPHERY

#include <arpa/inet.h>
#include <stdio.h>
#include <string.h>
#include <sys/socket.h>
#include <unistd.h>


enum GateStates {
    STATE_DEVICE_REST = 0,
    STATE_FIR_TRIGEERED = 1,
    STATE_RESET = 2,
    STATE_SEC_TRIGEERED = 3
};


void button_receiver(int client_fd, unsigned int* button_buffer, bool* button_activate, unsigned int* button_press)
{
    while(*button_activate) {
        if(recv(client_fd , button_buffer, 1 , 0) > 0){
            *button_press = *button_buffer; 
            // if get a signal 1, lower to above the ramp
            // if get a signal 2, drop the ball  
            printf("%u\n", *button_press);
            send(client_fd, button_buffer, 1, 0);
        }
    }
    close(client_fd);
}


#endif