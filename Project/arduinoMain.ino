#include <Arduino.h>

// ---------- DRIVING SETUP AND FUNCTIONS ---------- //
int topspeed = 255;
#define FORWARD 'w'
#define LEFT 'a'
#define RIGHT 'd'
#define BACK 's'
#define STOP 'x'
void Set_Speed(int Left, int Right){
  if (((int)Left)>topspeed) {Left = topspeed;}
  if (((int)Right)>topspeed) {Right = topspeed;}
  
  analogWrite(5,Left);    // Send a speed value (Left = 0-255) to Pin #5 for setting the rotation speed of the two left-side wheels.
  analogWrite(6,Right);   // Send a speed value (Right = 0-255) to Pin #6 for setting the rotation speed of the two right-side wheels.
}
void forward() {
  // Go forward
  digitalWrite(7, LOW);        // Set Pin #7 to LOW and set Pin #8 to HIGH, making two left-side wheels rotate forward.
  digitalWrite(8, HIGH);
  digitalWrite(9, HIGH);       // Set Pin #11 to LOW and set Pin #9 to HIGH, making two right-side wheels rotate forward.
  digitalWrite(11, LOW);}
void back() {
   // Go backward
  digitalWrite(7, HIGH);       // Set Pin #7 to HIGH and set Pin #8 to LOW, making two left-side wheels rotate backward.
  digitalWrite(8, LOW);
  digitalWrite(9, LOW);        // Set Pin #11 to HIGH and set Pin #9 to LOW, making two right-side wheels rotate backward.
  digitalWrite(11, HIGH);}
void left() {
  // Turn right
  digitalWrite(7, HIGH);       // Set Pin #7 to HIGH and set Pin #8 to LOW, making two left-side wheels rotate backward.
  digitalWrite(8, LOW);
  digitalWrite(9, HIGH);       // Set Pin #11 to LOW and set Pin #9 to HIGH, making two right-side wheels rotate forward.
  digitalWrite(11, LOW);}
void right() {
  // Turn left
  digitalWrite(7, LOW);        // Set Pin #7 to LOW and set Pin #8 to HIGH, making two left-side wheels rotate forward.
  digitalWrite(8, HIGH);
  digitalWrite(9, LOW);        // Set Pin #11 to HIGH and set Pin #9 to LOW, making two right-side wheels rotate backward.
  digitalWrite(11, HIGH);}
void stopcar() {
  // Stop
  analogWrite (5, 0);          // Set the rotation speed of left-side wheels to "0".
  analogWrite (6, 0);          // Set the rotation speed of right-side wheels to "0".
}   
void process_direction(char direction) {
  switch(direction) {
    case FORWARD: {
      forward();
      break;      
    }

    case LEFT: {
      forward();
      break;
    }

    case RIGHT: {
      forward();
      break;
    }

    case BACK: {
      back();
      break;
    }

    case STOP: {
      stopcar();
      break;
    }
  }
}
void motorSetup(){
  pinMode (5, OUTPUT);     // Pins #5, 7, 8 are used for controlling the two left-side wheels.
  pinMode (7, OUTPUT);
  pinMode (8, OUTPUT);
  pinMode (6, OUTPUT);     // Pins #6, 9, 11 are used for controlling the two right-side wheels
  pinMode (9, OUTPUT);
  pinMode (11, OUTPUT);
  stopcar();
}



// ---------- STEPPER SETUP AND FUNCTIONS ---------- //

#include <AccelStepper.h>
// the pins were being wacky so the pins here are not in same order as rover, works though 
#define N1 4  // 1N1
#define N2 10  // 1N2
#define N3 12  // 1N3
#define N4 13 // 1N4
#define stepsPerRev 4096
double spi = stepsPerRev / 12;
#define stepsPerIndex spi
double targetIndex = 0;
AccelStepper theStepper(AccelStepper::HALF4WIRE, N1,N2,N3,N4);
bool ALIGNED = false;

int indexToSteps(float index){
  return floor(index*stepsPerIndex);
}
float stepsToIndex(int steps){
  float indexPerStep = float(steps)/stepsPerIndex;
  return indexPerStep;
}
void runToIndex(int index){
  int steps = indexToSteps(index);
  theStepper.moveTo(steps);
}
bool weThere(){
  double tol = 1;
  double pos = theStepper.currentPosition();
  double target = theStepper.targetPosition();
  return (tol > abs(target - pos));
}
void stepperSetup() {
  //STEPPER SETUP
  theStepper.setMaxSpeed(1000); // Arbitrary 
  theStepper.setAcceleration(1000); // Arbitrary
  theStepper.moveTo(0); // moves to zero off start
}

// ---------- SERVO SETUP AND FUNCTIONS ---------- // 
#include <Servo.h>
Servo trapDoor;

void servoSetup(){
  trapDoor.attach(15);
  // sets the servo PWM pin to 15 pin on the arduino 
  // this is the same as the Analog or A1 pin 
  // the breakout board for the arduino has a special slot for it 
  // slot incldues power and ground as well 
}

void closeDoor(){
  trapDoor.write(178);
}

void openDoor(){
  trapDoor.write(160);
}



// ---------- MAIN SETUP --------- //
void setup() {
  Serial.begin(115200);
  motorSetup();
  stepperSetup();
  servoSetup();
}



void loop() {
  targetIndex = targetIndex + 1;
  bool there = 0;
  openDoor();
  delay(1000);
  closeDoor();
  while(!there){
      runToIndex(targetIndex);
      theStepper.run();
      there = weThere();
  }
  delay(1000);
  

  // while (Serial.available()) {
  //   String pid_command = Serial.readStringUntil('\n');
  //   pid_command.trim(); // Remove "\n" endline character

  //   // If STOP received, then stop the car motors
  //   if (pid_command == "STOP") {
  //     stopcar();
  //     continue;
  //   }

  //   // Parse into left/right speeds and direction
  //   int firstCommaIndex = pid_command.indexOf(',');
  //   int secondCommaIndex = pid_command.indexOf(',', firstCommaIndex + 1);

  //   // Process both motor direction and speed
  //   if (firstCommaIndex > 0 && secondCommaIndex > firstCommaIndex) {
  //     int leftSpeed = pid_command.substring(0, firstCommaIndex).toInt();
  //     int rightSpeed = pid_command.substring(firstCommaIndex + 1).toInt();
  //     char direction = pid_command.substring(secondCommaIndex + 1)[0];

  //     // Process motor direction
  //     process_direction(direction);
  //     Set_Speed(leftSpeed, rightSpeed);
  //   }
  // }
}
