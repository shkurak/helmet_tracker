// Bench test for a PWM servo (FT6335M: 500-2500 us = 0-360 deg, 1500 neutral).
// Serial commands (USB CDC, any baud), one per line:
//   p <us>   pulse width 500..2500; p 0 = no pulses (servo limp)
//   a <deg>  angle 0..360 -> 500 + deg * 2000/360 us
//   f <Hz>   frame rate 50..333 (default 50)
//   w <ms>   sweep 1000 -> 2000 -> 1000 us in 100 us steps, <ms> per step; any key stops
//   ?        status
// Signal on GPIO1 (XIAO ESP32-C5 pin D0). LED (GPIO27) blinks once per command.
const int PIN_SERVO = 1, PIN_LED = 27, BITS = 14;
int us = 0, hz = 50;

void out(int v) {
  us = v;
  ledcWrite(PIN_SERVO, v == 0 ? 0 : (uint32_t)((uint64_t)v * hz * (1 << BITS) / 1000000));
}
void status() { Serial.printf("servo %d us @ %d Hz on GPIO%d\n", us, hz, PIN_SERVO); }

void setup() {
  Serial.begin(115200);
  pinMode(PIN_LED, OUTPUT);
  ledcAttach(PIN_SERVO, hz, BITS);
  out(0);
}

void loop() {
  if (!Serial.available()) return;
  String s = Serial.readStringUntil('\n'); s.trim();
  if (!s.length()) return;
  digitalWrite(PIN_LED, !digitalRead(PIN_LED));
  char c = s[0]; float x = s.substring(1).toFloat();
  switch (c) {
    case 'p': if (x != 0 && (x < 500 || x > 2500)) { Serial.println("p: 500..2500 or 0"); break; }
              out((int)x); status(); break;
    case 'a': if (x < 0 || x > 360) { Serial.println("a: 0..360"); break; }
              out(lroundf(500 + x * 2000 / 360)); status(); break;
    case 'f': if (x < 50 || x > 333) { Serial.println("f: 50..333"); break; }
              hz = x; ledcChangeFrequency(PIN_SERVO, hz, BITS); out(us); status(); break;
    case 'w': { int ms = x > 0 ? x : 1000;
                for (int i = 0; i <= 20; i++) {
                  out(i <= 10 ? 1000 + i * 100 : 3000 - i * 100); status();
                  uint32_t t = millis();
                  while (millis() - t < (uint32_t)ms) if (Serial.available()) { Serial.println("sweep stopped"); return; }
                } break; }
    case '?': status(); break;
    default: Serial.println("p <us> | a <deg> | f <Hz> | w <ms> | ?");
  }
}
