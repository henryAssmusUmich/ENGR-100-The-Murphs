// =====================================================================
//  MedRover - Arduino main
// =====================================================================
#include <Arduino.h>
#include <AccelStepper.h>
#include <Servo.h>

#define BAUD_RATE 115200

// Drive motors
#define PIN_L_PWM 5
#define PIN_L_A   7
#define PIN_L_B   8
#define PIN_R_PWM 6
#define PIN_R_A   9
#define PIN_R_B   11
const int TOP_SPEED = 255;
const unsigned long DRIVE_TIMEOUT_MS = 1000;
#define USE_PIVOT_TURNS 0

// Drum stepper (28BYJ-48 + ULN2003)
#define N1 4
#define N2 10
#define N3 12
#define N4 13
const long  STEPS_PER_REV = 4096;
const int   NUM_SLOTS = 12;
const int   START_SLOT = 0;
const int   DRUM_DIRECTION = 1;
const float STEPPER_MAX_SPEED = 1000;
const float STEPPER_ACCEL = 1000;

// Trap door servo
#define SERVO_PIN 15
const int DOOR_CLOSED = 178;
const int DOOR_OPEN   = 160;
const unsigned long SETTLE_MS     = 200;
const unsigned long DOOR_OPEN_MS  = 1000;
const unsigned long DOOR_CLOSE_MS = 500;

// ------------------------------ DRIVE --------------------------------
#define FORWARD 'w'
#define LEFT    'a'
#define RIGHT   'd'
#define BACK    's'
#define STOPCH  'x'

bool motorsRunning = false;
unsigned long lastDriveCmd = 0;

void setSpeed(int left, int right) {
  analogWrite(PIN_L_PWM, constrain(left, 0, TOP_SPEED));
  analogWrite(PIN_R_PWM, constrain(right, 0, TOP_SPEED));
}

void setSides(bool leftForward, bool rightForward) {
  digitalWrite(PIN_L_A, leftForward ? LOW : HIGH);
  digitalWrite(PIN_L_B, leftForward ? HIGH : LOW);
  digitalWrite(PIN_R_A, rightForward ? HIGH : LOW);
  digitalWrite(PIN_R_B, rightForward ? LOW : HIGH);
}

void forward()   { setSides(true,  true);  }
void back()      { setSides(false, false); }
void pivotLeft() { setSides(false, true);  }
void pivotRight(){ setSides(true,  false); }

void stopCar() {
  analogWrite(PIN_L_PWM, 0);
  analogWrite(PIN_R_PWM, 0);
  motorsRunning = false;
}

bool processDirection(char d) {
  switch (d) {
    case FORWARD: forward(); return true;
    case LEFT:    if (USE_PIVOT_TURNS) pivotLeft();  else forward(); return true;
    case RIGHT:   if (USE_PIVOT_TURNS) pivotRight(); else forward(); return true;
    case BACK:    back(); return true;
    case STOPCH:  stopCar(); return false;
  }
  return false;
}

void motorSetup() {
  pinMode(PIN_L_PWM, OUTPUT); pinMode(PIN_L_A, OUTPUT); pinMode(PIN_L_B, OUTPUT);
  pinMode(PIN_R_PWM, OUTPUT); pinMode(PIN_R_A, OUTPUT); pinMode(PIN_R_B, OUTPUT);
  stopCar();
}

// ------------------------------ DRUM ---------------------------------
AccelStepper drum(AccelStepper::HALF4WIRE, N1, N2, N3, N4);
long drumIndex = START_SLOT;

long indexToSteps(long index) {
  return DRUM_DIRECTION * lround((double)index * STEPS_PER_REV / NUM_SLOTS);
}

int currentSlot() {
  int s = drumIndex % NUM_SLOTS;
  return s < 0 ? s + NUM_SLOTS : s;
}

void moveDrumToSlot(int slot) {
  int delta = slot - currentSlot();
  if (delta >  NUM_SLOTS / 2)  delta -= NUM_SLOTS;
  if (delta <= -NUM_SLOTS / 2) delta += NUM_SLOTS;
  drumIndex += delta;
  drum.moveTo(indexToSteps(drumIndex));
}

void stepperSetup() {
  drum.setMaxSpeed(STEPPER_MAX_SPEED);
  drum.setAcceleration(STEPPER_ACCEL);
  drum.setCurrentPosition(indexToSteps(drumIndex));
}

// ---------------------------- TRAP DOOR ------------------------------
Servo trapDoor;
void openDoor()  { trapDoor.write(DOOR_OPEN); }
void closeDoor() { trapDoor.write(DOOR_CLOSED); }
void servoSetup() { trapDoor.attach(SERVO_PIN); closeDoor(); }

// ------------------- DELIVERY (non-blocking state machine) -----------
enum DeliverState { IDLE, MOVING, SETTLING, DOOR_OPENED, DOOR_CLOSING };
DeliverState dState = IDLE;
int slotQueue[NUM_SLOTS];
int queueLen = 0, queuePos = 0;
unsigned long stateStart = 0;

bool delivering() { return dState != IDLE; }

void enterState(int s) { dState = DeliverState(s); stateStart = millis(); }

void beginNextSlot() {
  if (queuePos >= queueLen) {
    dState = IDLE;
    Serial.println("DONE");
    return;
  }
  int slot = slotQueue[queuePos];
  Serial.print("DISPENSING slot ");
  Serial.println(slot);
  moveDrumToSlot(slot);
  enterState(MOVING);
}

void startDelivery() {
  stopCar();
  queuePos = 0;
  beginNextSlot();
}

void updateDelivery() {
  unsigned long t = millis() - stateStart;
  switch (dState) {
    case IDLE: break;
    case MOVING:
      if (drum.distanceToGo() == 0) enterState(SETTLING);
      break;
    case SETTLING:
      if (t >= SETTLE_MS) { openDoor(); enterState(DOOR_OPENED); }
      break;
    case DOOR_OPENED:
      if (t >= DOOR_OPEN_MS) { closeDoor(); enterState(DOOR_CLOSING); }
      break;
    case DOOR_CLOSING:
      if (t >= DOOR_CLOSE_MS) { queuePos++; beginNextSlot(); }
      break;
  }
}

// ------------------------------ SERIAL -------------------------------
char lineBuf[64];
uint8_t lineLen = 0;
bool lineOverflow = false;

void handleDeliver(char *args) {
  if (delivering()) { Serial.println("BUSY"); return; }
  queueLen = 0;
  for (char *tok = strtok(args, ","); tok && queueLen < NUM_SLOTS; tok = strtok(NULL, ",")) {
    while (*tok == ' ') tok++;
    if (*tok < '0' || *tok > '9') continue;
    int s = atoi(tok);
    if (s >= 0 && s < NUM_SLOTS) slotQueue[queueLen++] = s;
  }
  if (queueLen == 0) { Serial.println("ERR no valid slots"); return; }
  startDelivery();
}

void handleDrive(char *line) {
  if (delivering()) return;
  char *c1 = strchr(line, ',');
  if (!c1) return;
  char *c2 = strchr(c1 + 1, ',');
  if (!c2 || c2[1] == '\0') return;

  int left  = (int)atof(line);
  int right = (int)atof(c1 + 1);
  char dir  = c2[1];

  if (processDirection(dir)) {
    setSpeed(left, right);
    motorsRunning = true;
    lastDriveCmd = millis();
  }
}

void handleLine(char *line) {
  int n = strlen(line);
  while (n > 0 && isspace(line[n - 1])) line[--n] = '\0';
  while (*line == ' ') line++;
  if (*line == '\0') return;

  if (strcmp(line, "STOP") == 0) {
    if (!delivering()) stopCar();
  } else if (strncmp(line, "DELIVER:", 8) == 0) {
    handleDeliver(line + 8);
  } else {
    handleDrive(line);
  }
}

void readSerial() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n') {
      if (!lineOverflow) { lineBuf[lineLen] = '\0'; handleLine(lineBuf); }
      lineLen = 0;
      lineOverflow = false;
    } else if (lineLen < sizeof(lineBuf) - 1) {
      lineBuf[lineLen++] = c;
    } else {
      lineOverflow = true;
    }
  }
}

// ------------------------------- MAIN --------------------------------
void setup() {
  Serial.begin(BAUD_RATE);
  motorSetup();
  stepperSetup();
  servoSetup();
  Serial.println("ARDUINO READY");
}

void loop() {
  readSerial();
  drum.run();
  updateDelivery();

  if (motorsRunning && !delivering() && DRIVE_TIMEOUT_MS > 0 &&
      millis() - lastDriveCmd > DRIVE_TIMEOUT_MS) {
    stopCar();
  }
}