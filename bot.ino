#include <SoftwareSerial.h>


const uint8_t JOY_X  = A0;
const uint8_t JOY_Y  = A1;
const uint8_t JOY_SW = 2;
const uint8_t BTN_PINS[8] = {3, 4, 5, 6, 7, 8, 9, 10};


SoftwareSerial bt(11, 12);  // RX, TX


// Set false if buttons are wired to GND (INPUT_PULLUP) instead of pull-downs
const bool BUTTONS_ACTIVE_HIGH = true;


const unsigned long SEND_INTERVAL_MS = 50;  // 20 Hz
unsigned long lastSend = 0;


void setup() {
  for (uint8_t i = 0; i < 8; i++) {
    pinMode(BTN_PINS[i], BUTTONS_ACTIVE_HIGH ? INPUT : INPUT_PULLUP);
  }
  pinMode(JOY_SW, INPUT_PULLUP);


  Serial.begin(9600);  // USB debug
  bt.begin(9600);      // HC-05
  Serial.println(F("Hydro Guardian remote ready"));
}


void loop() {
  if (millis() - lastSend < SEND_INTERVAL_MS) return;
  lastSend = millis();


  uint8_t x = analogRead(JOY_X) >> 2;  // 0-1023 -> 0-255
  uint8_t y = analogRead(JOY_Y) >> 2;


  uint8_t mask = 0;
  for (uint8_t i = 0; i < 8; i++) {
    bool pressed = (digitalRead(BTN_PINS[i]) == HIGH);
    if (!BUTTONS_ACTIVE_HIGH) pressed = !pressed;
    if (pressed) mask |= (1 << i);
  }
  uint8_t sw = (digitalRead(JOY_SW) == LOW) ? 1 : 0;


  uint8_t pkt[6];
  pkt[0] = 0xAA;
  pkt[1] = x;
  pkt[2] = y;
  pkt[3] = mask;
  pkt[4] = sw;
  pkt[5] = x ^ y ^ mask ^ sw;
  bt.write(pkt, 6);


  Serial.print(F("X=")); Serial.print(x);
  Serial.print(F(" Y=")); Serial.print(y);
  Serial.print(F(" BTN=")); Serial.print(mask, BIN);
  Serial.print(F(" SW=")); Serial.println(sw);
}