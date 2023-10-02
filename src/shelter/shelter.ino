#include <Servo.h>


#define SPKR_PIN    20
#define VALVE_PIN   14
#define SERVO_PIN   3 
#define IRLED_PIN   15
#define LED_PIN   13



#define BEAM_BROKEN  1
#define DOOR_OPEN_PWM 80
#define DOOR_CLOSE_PWM 5

// states
enum State {
  IDLE,
  GIVING_REWARD,
  OPENING_DOOR,
  CLOSING_DOOR,
  FLUSHING_PORTS
};

State current_state = IDLE;

bool calib_mode = false;

const byte numChars = 32;
char receivedChars[numChars];   // an array to store the received data
boolean newData = false;
int dataNumber = 0;  

// char place holders for functions
const char ch_NULL          = '0';
const char ch_GIVE_REWARD   = 'a';
const char ch_OPEN_DOOR     = 'b';
const char ch_CLOSE_DOOR    = 'c';
const char ch_TOGGLE_DOOR   = 'd';
const char ch_FLUSH_PORTS   = 'e';
const char ch_CALIB_MODE    = 'f';


const int delay_ms_sound_to_reward = 500;
int delay_ms_valve_open = 125;
int delay_ms_flush_ports = 2000;

//State variables
int sensor_state = 0;
bool door_state = true;
bool wait_for_ir_trigger = false;

Servo door;


void setup() {

  Serial.begin(115200);

  // Initialise pin modes
  pinMode(LED_PIN,OUTPUT);
  pinMode(SPKR_PIN,OUTPUT);
  pinMode(VALVE_PIN,OUTPUT);  
  pinMode(IRLED_PIN,INPUT_PULLUP);
 
  // Initialise servo
  door.attach(SERVO_PIN);
  delay(1000);

  //  Initial Conditions
  digitalWrite(VALVE_PIN,LOW);  
  deliver_reward();
  delay(100);
  open_door();
  delay(100);



}


void loop() {

  
  // read serial character
  if(Serial.available())
  {
    
    char receivedChar = Serial.read();
    
    switch (receivedChar)
    {
      case ch_GIVE_REWARD:
        // Serial.println("giving reward");
        deliver_reward();
        break;
      
      case ch_OPEN_DOOR:        
        open_door();
        wait_for_ir_trigger = false;
        break;
      
      case ch_CLOSE_DOOR:
        close_door();
        wait_for_ir_trigger = false;
        break;
      
      case ch_TOGGLE_DOOR:
        toggle_door();
        wait_for_ir_trigger = false;
        break;
      
      case ch_FLUSH_PORTS:
        flush_ports();
        wait_for_ir_trigger = false;
        break;
      
      case ch_CALIB_MODE:
        calib_mode = true;
        calibration_mode();
        break;
    }

  }

  else
  {
    digitalWrite(LED_PIN,LOW);
  }
  
      delay(1);

}

// delivers reward and publishes 
void deliver_reward()
{

  // make sound and delay a bit
  digitalWrite(SPKR_PIN,HIGH);
  delay(delay_ms_sound_to_reward);  
  digitalWrite(SPKR_PIN,LOW);

  // open and close valve
  digitalWrite(VALVE_PIN,HIGH);
  delay(delay_ms_valve_open);
  digitalWrite(VALVE_PIN,LOW);

  current_state = GIVING_REWARD;
  delay(10);
    
}

// flush_ports
void flush_ports()
{
  // make sound and delay a bit
  digitalWrite(SPKR_PIN,HIGH);
  digitalWrite(VALVE_PIN,HIGH);
  delay(delay_ms_flush_ports);    
  digitalWrite(VALVE_PIN,LOW);
  digitalWrite(SPKR_PIN,LOW);

  current_state = FLUSHING_PORTS;
  delay(10);    
}

// closes door and publishes 
void close_door()
{  
  door.write(DOOR_CLOSE_PWM);
  door_state = false;
  current_state = CLOSING_DOOR;
  delay(10);
}

// opens door and publishes 
void open_door()
{  
  door.write(DOOR_OPEN_PWM);  
  door_state = true;
  current_state = OPENING_DOOR;
  delay(10);
}

void toggle_door()
{
  if(door_state)
    close_door();
  else
    open_door();
}


void calibration_mode()
{
  dataNumber = 0;
  calib_mode=true;
  bool run_calib = false;
  bool update_valve_delay = false;
  Serial.println("in calib mode");
  while(calib_mode==true)
  {
    recvWithEndMarker();
    

    if(newData)
    {
      dataNumber = atoi(receivedChars);  
      if(int(dataNumber)>100)
      {
        run_calib = true; 
        if(update_valve_delay)
        {
          delay_ms_valve_open = dataNumber;
          update_valve_delay = false;
          Serial.print("updated valve delay ");
          Serial.print(delay_ms_valve_open);
          Serial.print(" ms");
          Serial.println();
        }
      }
      else if(int(dataNumber)==17)
      {
        update_valve_delay = true;
      }
      else
      {
        run_calib = false;
        update_valve_delay = false;
      }
      newData = false;  
      
    }
    else
    {
      dataNumber = 0;
    }
    

    if(dataNumber==6666)
    {
      calib_mode = false;
      break;
    }


    
    if(run_calib)
    {
        int calib_delay_ms_open = dataNumber;

        Serial.print("Calib: delay = ");
        Serial.print(calib_delay_ms_open);
        Serial.println();
        // make sound and delay a bit
        
        for(int i=0; i<5; i++ )
        {

          digitalWrite(SPKR_PIN,HIGH);
          delay(50);  
          digitalWrite(SPKR_PIN,LOW);
          delay(50);  
          
        }

        for(int i=0; i<50; i++ )
        {
          
          // open and close valve
          digitalWrite(VALVE_PIN,HIGH);
          delay(delay_ms_valve_open);
          digitalWrite(VALVE_PIN,LOW);
          delay(100);
          Serial.print(i);
          Serial.print(", ");
        }
        Serial.println();

      run_calib = false;
    }
    // ;

    delay(1);
  }
  Serial.println("exiting calib mode");
} 





void recvWithEndMarker() 
{

    static byte ndx = 0;
    char endMarker = '\n';
    char rc;
    
    if (Serial.available() > 0) {
        rc = Serial.read();

        if (rc != endMarker) {
            receivedChars[ndx] = rc;
            ndx++;
            if (ndx >= numChars) {
                ndx = numChars - 1;
            }
        }
        else {
            receivedChars[ndx] = '\0'; // terminate the string
            ndx = 0;
            newData = true;
        }

      
    }

    

}
