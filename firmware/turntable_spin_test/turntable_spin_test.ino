// First spin of the turntable stepper: ESP32-C3 + TMC2209 (standalone) + 17HS4401.
// One turn each way, 1 s pause. Wiring: EN GPIO4, STEP GPIO5, DIR GPIO6, VDD 3V3, common GND.
// MS1/MS2 measure 0 V (datasheet: 1/8), yet this board runs 1/32: 1600 steps gave 90 deg.
const int PIN_EN = 4, PIN_STEP = 5, PIN_DIR = 6;
const int STEPS_PER_TURN = 200 * 32;

void setup() {
  Serial.begin(115200);
  pinMode(PIN_EN, OUTPUT); pinMode(PIN_STEP, OUTPUT); pinMode(PIN_DIR, OUTPUT);
  digitalWrite(PIN_EN, LOW);           // driver on
}

void loop() {
  for (int dir = 0; dir < 2; dir++) {
    Serial.printf("turn dir=%d\n", dir);
    digitalWrite(PIN_DIR, dir);
    for (int i = 0; i < STEPS_PER_TURN; i++) {
      digitalWrite(PIN_STEP, HIGH); delayMicroseconds(5);
      digitalWrite(PIN_STEP, LOW);  delayMicroseconds(250);  // ~1.6 s per turn
    }
    delay(1000);
  }
}
