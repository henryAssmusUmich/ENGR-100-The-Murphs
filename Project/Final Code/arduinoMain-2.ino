// =====================================================================
//  MedRover - Arduino main
//  Follows the line using PID commands from the line ESP32 and, when the
//  laptop detects a stop, rotates the drum to each requested slot and
//  opens/closes the trap door to dispense it.
//
//  Everything arrives on the hardware Serial (pins 0/1) from the ESP32 at
//  115200 baud. Lines understood:
//    "123.00,140.00,w"   left speed, right speed, direction (w/a/d/s/x)
//    "STOP"              stop the drive motors
//    "DELIVER:3,7"       stop, dispense slots 3 then 7, then reply "DONE"
//  Anything else (ESP32 boot/debug text) is ignored.
//
//  Bench test: open Serial Monitor at 115200, line ending "Newline",
//  and type DELIVER:3  (disconnect the ESP32 from pin 0 first).
// =====================================================================
#include <Arduino.h>
#include <AccelStepper.h>
#include <Servo.h>

// --------------------------- SETTINGS --------------------------------
#define BAUD_RATE 115200

// Drive motors
#define PIN_L_PWM 5     // left speed
#define PIN_L_A   7     // left direction
#define PIN_L_B   8
#define PIN_R_PWM 6     // right speed
#define PIN_R_A   9     // right direction
#define PIN_R_B   11
const int TOP_SPEED = 260;
// Stop the motors if no drive command arrives for this long (0 = never).
// Protects against a crashed laptop script driving the rover off the line.
const unsigned long DRIVE_TIMEOUT_MS = 1000;
// 0 = 'a'/'d' drive both sides forward and steer with speed difference only
//     (what your old code did). 1 = pivot in place on sharp turns.
#define USE_PIVOT_TURNS 0

// Drum stepper (28BYJ-48 + ULN2003). Pin order kept from your working code.
#define N1 4
#define N2 10
#define N3 12
#define N4 13
const long  STEPS_PER_REV = 4096;
const int   NUM_SLOTS = 12;          // must match NUM_SLOTS in ball_detect
const int   START_SLOT = 0;          // slot sitting over the trap door at power-up
const int   DRUM_DIRECTION = 1;      // set to -1 if slot numbers count the wrong way
const float STEPPER_MAX_SPEED = 1000;
const float STEPPER_ACCEL = 1000;

// Trap door servo
#define SERVO_PIN 15                 // A1
const int DOOR_CLOSED = 178;
const int DOOR_OPEN   = 160;
const unsigned long SETTLE_MS     = 200;   // pause after the drum stops
const unsigned long DOOR_OPEN_MS  = 1000;  // how long the door stays open
const unsigned long DOOR_CLOSE_MS = 500;   // time for the door to shut before moving on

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

// Returns false for STOP so the caller doesn't re-apply speeds.
bool processDirection(char d) {
  switch (d) {
    case FORWARD: forward(); return true;
    case LEFT:    if (USE_PIVOT_TURNS) pivotLeft();  else forward(); return true;
    case RIGHT:   if (USE_PIVOT_TURNS) pivotRight(); else forward(); return true;
    case BACK:    back(); return true;
    case STOPCH:  stopCar(); return false;
  }
  return false;   // unknown character
}

void motorSetup() {
  pinMode(PIN_L_PWM, OUTPUT); pinMode(PIN_L_A, OUTPUT); pinMode(PIN_L_B, OUTPUT);
  pinMode(PIN_R_PWM, OUTPUT); pinMode(PIN_R_A, OUTPUT); pinMode(PIN_R_B, OUTPUT);
  stopCar();
}

// ------------------------------ DRUM ---------------------------------
AccelStepper drum(AccelStepper::HALF4WIRE, N1, N2, N3, N4);
long drumIndex = START_SLOT;   // unbounded count of slots turned; slot = drumIndex mod NUM_SLOTS

// Computed from the absolute index each time so 4096/12 = 341.33 never drifts.
long indexToSteps(long index) {
  return DRUM_DIRECTION * lround((double)index * STEPS_PER_REV / NUM_SLOTS);
}

int currentSlot() {
  int s = drumIndex % NUM_SLOTS;
  return s < 0 ? s + NUM_SLOTS : s;
}

// Turn the shortest way to put `slot` over the trap door.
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
// Non-blocking so Serial keeps getting drained while dispensing; a delay()
// here would overflow the 64-byte RX buffer with PID lines and corrupt them.
enum DeliverState { IDLE, MOVING, SETTLING, DOOR_OPENED, DOOR_CLOSING };
DeliverState dState = IDLE;
int slotQueue[NUM_SLOTS];
int queueLen = 0, queuePos = 0;
unsigned long stateStart = 0;

bool delivering() { return dState != IDLE; }

// Takes an int (not DeliverState): the Arduino IDE auto-generates function
// prototypes at the top of the file, before the enum exists.
void enterState(int s) { dState = (DeliverState)s; stateStart = millis(); }

void beginNextSlot() {
  if (queuePos >= queueLen) {
    dState = IDLE;
    Serial.println("DONE");          // laptop waits for this
    return;                          // motors stay stopped until the next PID line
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

// "DELIVER:3,7" -> queue slots 3 and 7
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

// "123.00,140.00,w"
void handleDrive(char *line) {
  char *c1 = strchr(line, ',');
  if (!c1) return;
  char *c2 = strchr(c1 + 1, ',');
  if (!c2 || c2[1] == '\0') return;
  if (delivering()) return;          // ignore steering while dispensing

  int left  = (int)atof(line);
  int right = (int)atof(c1 + 1);
  char dir  = c2[1];

  if (processDirection(dir)) {
    setSpeed(left, right);
    motorsRunning = true;
  }
  lastDriveCmd = millis();
}

void handleLine(char *line) {
  // trim trailing whitespace / '\r'
  int n = strlen(line);
  while (n > 0 && isspace(line[n - 1])) line[--n] = '\0';
  while (*line == ' ') line++;
  if (*line == '\0') return;

  if (strcmp(line, "STOP") == 0) {
    if (!delivering()) stopCar();
  } else if (strncmp(line, "DELIVER:", 8) == 0) {
    handleDeliver(line + 8);
  } else {
    handleDrive(line);               // silently ignores non-matching text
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
      lineOverflow = true;           // drop over-long garbage lines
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
  drum.run();                        // must be called as often as possible
  updateDelivery();

  if (motorsRunning && !delivering() && DRIVE_TIMEOUT_MS > 0 &&
      millis() - lastDriveCmd > DRIVE_TIMEOUT_MS) {
    stopCar();
  }
}
