#include <Servo.h>


#define SPKR_PIN    20
#define VALVE_PIN   14
#define SERVO_PIN   3 
#define IRLED_PIN   15
#define LED_PIN   13



#define BEAM_BROKEN  1
#define DOOR_OPEN_PWM 80
#define DOOR_CLOSE_PWM 5


bool calib_mode = false;
 
// serial communication
const byte numChars = 32;
char receivedChars[numChars];   // an array to store the received data
boolean newData = false;
// int dataNumber = 0;  

// char place holders for functions
const char ch_NULL                = '0';
const char ch_GIVE_REWARD         = 'a';
const char ch_OPEN_DOOR           = 'b';
const char ch_CLOSE_DOOR          = 'c';
const char ch_TOGGLE_DOOR         = 'd';
const char ch_FLUSH_PORTS         = 'e';
const char ch_OPEN_PORTS          = 'f';
const char ch_CLOSE_PORTS         = 'g';
const char ch_TEST_VALVE_DELAY    = 'h';
const char ch_UPDATE_VALVE_DELAY  = 'i';


const int delay_ms_sound_to_reward = 500;
volatile int delay_ms_valve_open = 125;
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
        break;
      
      case ch_CLOSE_DOOR:
        close_door();
        break;
      
      case ch_TOGGLE_DOOR:
        toggle_door();
        break;
      
      case ch_FLUSH_PORTS:
        flush_ports();
        break;
      
      case ch_TEST_VALVE_DELAY:
        calib_mode = true;
        test_valve_delay();
        break;
      
      case ch_UPDATE_VALVE_DELAY:
        update_valve_delay();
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
  digitalWrite(LED_PIN,HIGH);       //remove for deploy  
  delay(delay_ms_valve_open);
  digitalWrite(VALVE_PIN,LOW);
  digitalWrite(LED_PIN,LOW);        //remove for deploy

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

  delay(10);    
}

// closes door and publishes 
void close_door()
{  
  door.write(DOOR_CLOSE_PWM);
  door_state = false;
  delay(10);
}

// opens door and publishes 
void open_door()
{  
  door.write(DOOR_OPEN_PWM);  
  door_state = true;
  delay(10);
}

void toggle_door()
{
  if(door_state)
    close_door();
  else
    open_door();
}


void test_valve_delay()
{
  Serial.println("mode: test valve delay");

  int dataNumber = 0;
  receivedChars[numChars] = {'0'};
  

  while(true)
  {
    recvWithEndMarker();
    
    if(newData)
    {
      dataNumber = atoi(receivedChars);  
      
      if(int(dataNumber)>100)
      {
        // int calib_delay_ms_open = v;

        Serial.print("Calib: delay = ");
        Serial.print(dataNumber);
        Serial.println();
        
        // make sound and delay a bit
        sound_alert_short();
  
        //run 50 iterations of valve open/close
        for(int i=0; i<50; i++ )
        {          
          // open and close valve
          digitalWrite(VALVE_PIN,HIGH);
          digitalWrite(LED_PIN,HIGH);     //remove for deploy          
          delay(dataNumber);
          digitalWrite(VALVE_PIN,LOW);
          digitalWrite(LED_PIN,LOW);     //remove for deploy
          delay(500);
          Serial.print(i);
          Serial.print(", ");
        }

        newData = false;
        Serial.println();
        break;        
      }
 
    }
    else
    {
      dataNumber = 0;
    }
    
    delay(1);
  }
  
  Serial.println("exiting calib mode");
} 


void update_valve_delay()
{
  Serial.println("mode: update valve delay");
  
  int dataNumber = 0;
  receivedChars[numChars] = {'0'}; 
  int temp_delay;
  while(true)
  {
    recvWithEndMarker();

    if(newData)
    {
      dataNumber = atoi(receivedChars);  
      
      if(int(dataNumber)>100)
      {
          delay_ms_valve_open = dataNumber;
          Serial.print("updating valve delay to ");
          Serial.print(dataNumber);
          Serial.print(" ms");
          Serial.println();
          break;
      }
      newData = false;  
      
    }
    else
    {
      dataNumber = 0;
    }
    
    delay(1);
  }
  Serial.print("updated valve delay to ");
  Serial.print(delay_ms_valve_open);
  Serial.print(" ms");
  Serial.println();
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


void sound_alert_short()
{
  for(int i=0; i<10; i++ )
  {

    digitalWrite(SPKR_PIN,HIGH);
    delay(10);  
    digitalWrite(SPKR_PIN,LOW);
    delay(10);  
    
  }

}

void sound_alert_long()
{
  for(int i=0; i<5; i++ )
  {

    digitalWrite(SPKR_PIN,HIGH);
    delay(50);  
    digitalWrite(SPKR_PIN,LOW);
    delay(50);  
    
  }

}