#include <Servo.h>


// ===== PINS =====
const uint8_t ENA = 5, IN1 = A0, IN2 = A1;
const uint8_t ENB = 6, IN3 = A2, IN4 = A3;
const uint8_t RELAY_PIN = A4;


enum ServoId {
  L_BASE, L_ELBOW, L_GRIP,
  R_BASE, R_ELBOW, R_GRIP,
  DISP1, DISP2, DISP3, DISP4,
  NUM_SERVOS
};
const uint8_t SERVO_PINS[NUM_SERVOS] = {2, 3, 4, 7, 8, 9, 10, 11, 12, 13};


// ===== TUNING =====
const bool RELAY_ACTIVE_LOW   = true;
const bool INVERT_JOY_Y       = true;
const bool INVERT_JOY_X       = false;
const bool INVERT_LEFT_MOTOR  = false;
const bool INVERT_RIGHT_MOTOR = false;


const int JOY_DEADZONE    = 20;
const int MAX_MOTOR_SPEED = 255;


const int HOME_ANGLE[NUM_SERVOS] = {
  90, 90, 40,     // left base, elbow, gripper(open)
  90, 90, 140,    // right base, elbow, gripper(open)
  0, 0, 0, 0      // cartridges closed
};
const int ARM_MIN = 10, ARM_MAX = 170;
const int L_GRIP_OPEN = 40,  L_GRIP_CLOSED = 110;
const int R_GRIP_OPEN = 140, R_GRIP_CLOSED = 70;
const int ARM_MAX_STEP = 3;


const int DISP_CLOSED = 0, DISP_OPEN = 90;
const unsigned long DISP_OPEN_MS  = 800;
const unsigned long VALVE_MAX_MS  = 15000;
const unsigned long FAILSAFE_MS   = 500;
const unsigned long ARM_UPDATE_MS = 20;


// ===== STATE =====
Servo servos[NUM_SERVOS];
int angle[NUM_SERVOS];


enum Mode { MODE_DRIVE, MODE_LEFT_ARM, MODE_RIGHT_ARM };
Mode mode = MODE_DRIVE;


uint8_t joyX = 128, joyY = 128, btnMask = 0, prevMask = 0, joySw = 0, prevSw = 0;
unsigned long lastPacket = 0, lastArmUpdate = 0;


bool leftGripClosed = false, rightGripClosed = false;
bool valveOn = false;
unsigned long valveOnSince = 0;
unsigned long dispCloseAt[4] = {0, 0, 0, 0};


uint8_t buf[6];
uint8_t bufIdx = 0;


// ===== HELPERS =====
void writeServo(uint8_t id, int a) {
  a = constrain(a, 0, 180);
  angle[id] = a;
  servos[id].write(a);
}


void setMotor(uint8_t en, uint8_t a, uint8_t b, int speed, bool invert) {
  if (invert) speed = -speed;
  speed = constrain(speed, -MAX_MOTOR_SPEED, MAX_MOTOR_SPEED);
  if (speed > 0)      { digitalWrite(a, HIGH); digitalWrite(b, LOW);  }
  else if (speed < 0) { digitalWrite(a, LOW);  digitalWrite(b, HIGH); }
  else                { digitalWrite(a, LOW);  digitalWrite(b, LOW);  }
  analogWrite(en, abs(speed));
}


void stopMotors() {
  setMotor(ENA, IN1, IN2, 0, false);
  setMotor(ENB, IN3, IN4, 0, false);
}


void setValve(bool on) {
  valveOn = on;
  if (on) valveOnSince = millis();
  digitalWrite(RELAY_PIN, (on ^ RELAY_ACTIVE_LOW) ? HIGH : LOW);
}


int axis(uint8_t raw, bool invert) {
  int v = (int)raw - 128;
  if (invert) v = -v;
  if (abs(v) < JOY_DEADZONE) return 0;
  return v;
}


void setGrip(bool left, bool closed) {
  if (left) { leftGripClosed = closed;  writeServo(L_GRIP, closed ? L_GRIP_CLOSED : L_GRIP_OPEN); }
  else      { rightGripClosed = closed; writeServo(R_GRIP, closed ? R_GRIP_CLOSED : R_GRIP_OPEN); }
}


void homeArms() {
  for (uint8_t i = L_BASE; i <= R_GRIP; i++) writeServo(i, HOME_ANGLE[i]);
  leftGripClosed = rightGripClosed = false;
}


void emergencyStop() {
  stopMotors();
  setValve(false);
  mode = MODE_DRIVE;
}


// ===== INPUT =====
void handleButtons() {
  uint8_t pressed = btnMask & ~prevMask;
  prevMask = btnMask;


  for (uint8_t i = 0; i < 4; i++) {            // B1..B4 cartridges
    if (pressed & (1 << i)) {
      writeServo(DISP1 + i, DISP_OPEN);
      dispCloseAt[i] = millis() + DISP_OPEN_MS;
    }
  }
  if (pressed & (1 << 4)) setValve(!valveOn);  // B5 valve


  if (pressed & (1 << 5)) {                    // B6 mode
    stopMotors();
    mode = (Mode)((mode + 1) % 3);
  }
  if (pressed & (1 << 6)) {                    // B7 gripper
    if (mode == MODE_LEFT_ARM)       setGrip(true,  !leftGripClosed);
    else if (mode == MODE_RIGHT_ARM) setGrip(false, !rightGripClosed);
    else { bool c = !(leftGripClosed && rightGripClosed); setGrip(true, c); setGrip(false, c); }
  }
  if (pressed & (1 << 7)) homeArms();          // B8 home


  if (joySw && !prevSw) emergencyStop();       // joystick press
  prevSw = joySw;
}


void readBluetooth() {
  while (Serial.available()) {
    uint8_t c = Serial.read();
    if (bufIdx == 0) {
      if (c == 0xAA) buf[bufIdx++] = c;
    } else {
      buf[bufIdx++] = c;
      if (bufIdx == 6) {
        bufIdx = 0;
        if ((buf[1] ^ buf[2] ^ buf[3] ^ buf[4]) == buf[5]) {
          joyX = buf[1]; joyY = buf[2]; btnMask = buf[3]; joySw = buf[4];
          lastPacket = millis();
          handleButtons();
        }
      }
    }
  }
}


// ===== SETUP / LOOP =====
void setup() {
  Serial.begin(9600);


  pinMode(ENA, OUTPUT); pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
  pinMode(ENB, OUTPUT); pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT);
  pinMode(RELAY_PIN, OUTPUT);
  stopMotors();
  setValve(false);


  for (uint8_t i = 0; i < NUM_SERVOS; i++) {
    servos[i].attach(SERVO_PINS[i]);
    writeServo(i, HOME_ANGLE[i]);
    delay(150);
  }
}


void loop() {
  readBluetooth();
  unsigned long now = millis();


  if (now - lastPacket > FAILSAFE_MS) {        // signal lost
    stopMotors();
    joyX = joyY = 128;
  }


  int x = axis(joyX, INVERT_JOY_X);
  int y = axis(joyY, INVERT_JOY_Y);


  if (mode == MODE_DRIVE) {
    int throttle = map(y, -128, 127, -MAX_MOTOR_SPEED, MAX_MOTOR_SPEED);
    int turn     = map(x, -128, 127, -MAX_MOTOR_SPEED, MAX_MOTOR_SPEED);
    if (y == 0) throttle = 0;
    if (x == 0) turn = 0;
    setMotor(ENA, IN1, IN2, throttle + turn, INVERT_LEFT_MOTOR);
    setMotor(ENB, IN3, IN4, throttle - turn, INVERT_RIGHT_MOTOR);
  }
  else if (now - lastArmUpdate >= ARM_UPDATE_MS) {
    lastArmUpdate = now;
    uint8_t base  = (mode == MODE_LEFT_ARM) ? L_BASE  : R_BASE;
    uint8_t elbow = (mode == MODE_LEFT_ARM) ? L_ELBOW : R_ELBOW;
    int dBase  = (x * ARM_MAX_STEP) / 128;
    int dElbow = (y * ARM_MAX_STEP) / 128;
    if (mode == MODE_RIGHT_ARM) { dBase = -dBase; dElbow = -dElbow; }
    if (dBase)  writeServo(base,  constrain(angle[base]  + dBase,  ARM_MIN, ARM_MAX));
    if (dElbow) writeServo(elbow, constrain(angle[elbow] + dElbow, ARM_MIN, ARM_MAX));
  }


  for (uint8_t i = 0; i < 4; i++) {            // close cartridges
    if (dispCloseAt[i] && (long)(now - dispCloseAt[i]) >= 0) {
      writeServo(DISP1 + i, DISP_CLOSED);
      dispCloseAt[i] = 0;
    }
  }


  if (valveOn && now - valveOnSince > VALVE_MAX_MS) setValve(false);
}