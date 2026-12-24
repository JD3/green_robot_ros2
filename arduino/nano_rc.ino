// nano_rc.ino Dec 23, 2026 <- b280.ino June 2, 26
//
// 1.) Added new command type 'D' for distance.
//
// Preferences.txt Additional Board Manager URLs:
// https://downloads.arduino.cc/packages/package_index.json

const int duration_min = 992;
const int duration_max = 1472;
const int ch5_duration_min = 992;
const int ch5_duration_max = 1992;

volatile int receiver_pin[3] = {2,3,5};
volatile unsigned long pulse_duration[3];
volatile int pwm[3];
volatile char pwm_2char;
volatile char c='3';

bool b = false;
char lastchar;
volatile unsigned long start_micros;
volatile unsigned long target_micros;
volatile unsigned long current_micros;

#define remote_increment 3000000

void setup() {
int i,j;

  do
  {
    Serial.begin(9600,SERIAL_8N1);
    delay(2);
  } while (!Serial);
  //dbg
  //Serial.println("Got Serial"); //dbg

  start_micros = micros();
  target_micros = start_micros + remote_increment;

  for (i=0; i<3; pinMode(receiver_pin[i],INPUT),i++);

  pulse_duration[2] = pulseInLong(receiver_pin[2],HIGH);
  pwm[2] = map(pulse_duration[2],ch5_duration_min,ch5_duration_max,0,100);
  if (pwm[2] > 90)    
    pwm_2char = '1';
  else if (pwm[2] > 40)    
    pwm_2char = '2';
  else if (pwm[2] >= 0)    
    pwm_2char = '3';
}

void CheckDistMsg()
{
  char c_dist;
  if (Serial.available() > 0)
    c_dist=Serial.read();        
  if (c_dist=='1' && c!='2')
    c='D';
}

void GetRemote(){  

  pulse_duration[0] = pulseInLong(receiver_pin[0],HIGH);
  pwm[0] = map(pulse_duration[0],duration_min,duration_max,0,100);

  pulse_duration[1] = pulseInLong(receiver_pin[1],HIGH);
  pwm[1] = map(pulse_duration[1],duration_min,duration_max,0,100);  

}

void loop() {  
  
  int bytesAvailable;
  bool b=false;

  current_micros = micros();
  if (target_micros < current_micros)
  {
    pulse_duration[2] = pulseInLong(receiver_pin[2],HIGH);
    pwm[2] = map(pulse_duration[2],ch5_duration_min,ch5_duration_max,0,100);
    if (pwm[2] > 90)    
      pwm_2char = '1';
    else if (pwm[2] > 40)    
      pwm_2char = '2';
    else if (pwm[2] >= 0 )          
      pwm_2char = '3';    
    target_micros = micros() + remote_increment;    
  }  

  //dbg
  //Serial.print("pulse_duration[2]: ");
  //Serial.println(pulse_duration[2]);  
  //Serial.print("pwm[2]: ");    
  //Serial.println(pwm[2]);    
  //delay(1000);
  
  GetRemote();  

//Serial.print("pulse_duration[0]: ");  
//Serial.println(pulse_duration[0]);  
//Serial.print("pwm[0]: "); 
//Serial.println(pwm[0]);  
//delay(500);

//Serial.print("pwm[1]: "); 
//Serial.println(pwm[1]);  
//delay(500);
 
  switch (pwm_2char)  
  {
  case '1':
  {    
  if (pwm[0] > 190)
    c='2';
  else if (pwm[0] < 90)
    c='1';
  else if (pwm[1] > 190)
    c='4';
  else if (pwm[1] < 90 && pwm[1] > 0)
    c='5';    
  else c='3';
    break;
  }
  case '2':
  {    
    if (pwm[0] > 190)
      c='7';
    else if (pwm[0] < 90)
      c='6';
    else if (pwm[1] > 190)
      c='8';
    else if (pwm[1] < 90 && pwm[1] > 0)
      c='9';    
    else c='3';
    break;
  }
  case '3':
  {
    c='#';  
    break;
  }
 }

 CheckDistMsg();

 if (Serial.availableForWrite() > 0)  
  Serial.write(c);
    
}
