#include <Arduino.h>
#include <Servo.h>
Servo trapDoor;

void servoSetup(){
  trapDoor.attach(15);
  // sets the servo PWM pin to 15 pin on the arduino 
  // this is the same as the Analog or A1 pin 
  // the breakout board for the arduino has a special slot for it 
  // slot incldues power and ground as well 

}

void setup() {
  servoSetup();
}

void loop() {
  trapDoor.write(178); // closed position is 180 degrees 
  trapDoor.write(173); // This is the open position 
  // both open and closed positions are subject to tweaking
}
