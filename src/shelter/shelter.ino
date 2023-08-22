#include <Servo.h>


#define SPKR_PIN    20
#define VALVE_PIN   14
#define SERVO_PIN   3 
#define IRLED_PIN   15

#define TRIAL_SETUP   0
#define TRIAL_START   1
#define TRIAL_SUCCESS 2
#define TRIAL_FAIL    10
#define CMD_DOOR_CLOSE 20
#define CMD_DOOR_OPEN  21
#define CMD_REWARD     22 
#define WAIT      100

#define BEAM_BROKEN  1
#define DOOR_OPEN_PWM 80
#define DOOR_CLOSE_PWM 5


const int delay_ms_sound_to_reward = 500;
const int delay_ms_valve_open = 125;
const int delay_ms_flush_ports = 2000;

//State variables
int sensor_state = 0;
int shelter_state = TRIAL_SETUP;

Servo door;

void setup() {

  Serial.begin(115200);

  // Initialise pin modes
  pinMode(SPKR_PIN,OUTPUT);
  pinMode(VALVE_PIN,OUTPUT);  
  pinMode(IRLED_PIN,INPUT_PULLUP);
  
  // Initialise servo
  door.attach(SERVO_PIN);
  delay(1000);

  //  Initial Conditions
  digitalWrite(VALVE_PIN,LOW);  
  deliver_reward();
  delay(1000);
  open_door();
  delay(1000);



}

void loop() {

  
  if(Serial.available())
  {
    String receivedString = Serial.readString();
    const char* charPtr = receivedString.c_str();
    int hashCommand = hash(charPtr);

    if (hashCommand == hash("give_reward"))        
        deliver_reward();                

    else if (hashCommand == hash("flush_ports"))        
        flush_ports();                
    
    else if (hashCommand == hash("open_door"))        
        open_door();                        
    
    else if (hashCommand == hash("close_door"))                
        close_door();                        
        


  }
    
    
  
    

    
  delay(1);

}

// delivers reward and publishes 
void deliver_reward(){

  // make sound and delay a bit
  digitalWrite(SPKR_PIN,HIGH);
  delay(delay_ms_sound_to_reward);  
  digitalWrite(SPKR_PIN,LOW);

  // open and close valve
  digitalWrite(VALVE_PIN,HIGH);
  delay(delay_ms_valve_open);
  digitalWrite(VALVE_PIN,LOW);
  delay(100);
    
}

// flush_ports
void flush_ports(){

  // make sound and delay a bit
  digitalWrite(SPKR_PIN,HIGH);
  digitalWrite(VALVE_PIN,HIGH);
  delay(delay_ms_flush_ports);    
  digitalWrite(VALVE_PIN,LOW);
  digitalWrite(SPKR_PIN,LOW);
  delay(100);
    
}

// closes door and publishes 
void close_door(){  
  door.write(DOOR_CLOSE_PWM);
  delay(150);
}

// opens door and publishes 
void open_door(){  
  door.write(DOOR_OPEN_PWM);  
  delay(150);
}


// Hash function to convert a string to an integer
unsigned long hash(const char *str) {
    unsigned long hash = 5381;
    int c;
    while ((c = *str++)) {
        hash = ((hash << 5) + hash) + c;
    }
    return hash;
}
