#ifndef PERIPHERY
#define PERIPHERY

#include <arpa/inet.h>
#include <stdio.h>
#include <string.h>
#include <sys/socket.h>
#include <unistd.h>

void button_receiver(int client_fd, unsigned int* button_buffer, bool* button_activate, unsigned int* button_press)
{
    while(*button_activate) {
        if(recv(client_fd , button_buffer , 1 , 0) > 0){
            *button_press = *button_buffer;
            printf("%u\n", *button_press);
            // send(client_fd, button_buffer, 1, 0);
        }
        // // give a time out 
        // if (*button_press) {
        //     // delay for 50ms
        //     usleep(50000);
        // }
    }
    close(client_fd);
}


#endif