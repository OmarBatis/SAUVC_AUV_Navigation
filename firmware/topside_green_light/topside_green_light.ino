/* Top-side green lamp: sends the SAUVC flare order to the AUV (rule 9.4 / 10.4).
 *
 * Board: ESP32 / Arduino Uno / Nano (any 5 V or 3.3 V Arduino). Lamp: high-power green LED
 * (e.g. 3-10 W, 520-530 nm, in a potted underwater housing or behind a window, beam facing the
 * arena, 30-40 cm below the surface, single tether - top-side equipment stays in the starting
 * zone) driven by a logic-level N-MOSFET (IRLZ44N) on LAMP_PIN with a constant-current LED driver
 * or a series resistor sized for the LED. ON = 1, OFF = 0.
 *
 * Frame (same as src/auv_autonomy/auv_autonomy/optical_comms.py), bit period 400 ms:
 *   1 1 1 1 0 | b2 b1 b0 p | 0 0 0      repeated continuously while an order is set
 *   b2..b0: index of the order: 0 R-Y-B, 1 R-B-Y, 2 Y-R-B, 3 Y-B-R, 4 B-R-Y, 5 B-Y-R; p = even parity
 *
 * Setting the order (after the judges announce it):
 *   - buttons: three momentary buttons R, Y, B (to GND, INPUT_PULLUP) pressed in the order's sequence
 *     (e.g. R then B then Y); the lamp starts after the third press; holding any button 2 s clears;
 *   - or serial (USB, 115200 baud) from the poolside laptop: "ORDER R-B-Y\n"
 *     (python3 scripts/topside_lamp.py --port /dev/ttyUSB0 R-B-Y), "STOP\n" switches the lamp off,
 *     "TEST\n" blinks 1 s on / 1 s off for aiming.
 * The status LED (LED_BUILTIN) mirrors the lamp.
 */
#include <Arduino.h>

const int LAMP_PIN = 5;
const int BUTTON_R = 6, BUTTON_Y = 7, BUTTON_B = 8;
const unsigned long BIT_MS = 400;
const char *ORDERS[6] = {"R-Y-B", "R-B-Y", "Y-R-B", "Y-B-R", "B-R-Y", "B-Y-R"};

uint8_t frame[12];
int order_index = -1;            /* -1 = no order: lamp off */
bool test_mode = false;
unsigned long frame_start = 0;
char pressed[3]; int presses = 0;
String line;

void build_frame(int index) {
  const uint8_t pre[5] = {1, 1, 1, 1, 0};
  for (int i = 0; i < 5; ++i) frame[i] = pre[i];
  uint8_t b2 = (index >> 2) & 1, b1 = (index >> 1) & 1, b0 = index & 1;
  frame[5] = b2; frame[6] = b1; frame[7] = b0; frame[8] = b2 ^ b1 ^ b0;
  frame[9] = frame[10] = frame[11] = 0;
}

int parse_order(const char *text) {
  for (int i = 0; i < 6; ++i) if (strncmp(text, ORDERS[i], 5) == 0) return i;
  return -1;
}

void set_order(int index) {
  order_index = index; test_mode = false;
  if (index >= 0) { build_frame(index); frame_start = millis(); Serial.print("LAMP "); Serial.println(ORDERS[index]); }
  else Serial.println("LAMP OFF");
}

void lamp(bool on) { digitalWrite(LAMP_PIN, on ? HIGH : LOW); digitalWrite(LED_BUILTIN, on ? HIGH : LOW); }

void handle_line(String text) {
  text.trim(); text.toUpperCase();
  if (text.startsWith("ORDER ")) {
    int index = parse_order(text.c_str() + 6);
    if (index < 0) Serial.println("ERR order must be a permutation of R, Y, B such as R-B-Y");
    else set_order(index);
  } else if (text == "STOP") set_order(-1);
  else if (text == "TEST") { order_index = -1; test_mode = true; Serial.println("LAMP TEST"); }
  else Serial.println("ERR commands: ORDER R-B-Y | STOP | TEST");
}

void poll_buttons() {
  static int last[3] = {HIGH, HIGH, HIGH}; static unsigned long down_since[3] = {0, 0, 0};
  const int pins[3] = {BUTTON_R, BUTTON_Y, BUTTON_B}; const char names[3] = {'R', 'Y', 'B'};
  for (int k = 0; k < 3; ++k) {
    int state = digitalRead(pins[k]);
    if (state == LOW && last[k] == HIGH) down_since[k] = millis();
    if (state == LOW && millis() - down_since[k] > 2000) { presses = 0; set_order(-1); }
    if (state == HIGH && last[k] == LOW && millis() - down_since[k] > 30 && millis() - down_since[k] < 2000) {
      pressed[presses++] = names[k];
      if (presses == 3) {
        char text[6] = {pressed[0], '-', pressed[1], '-', pressed[2], 0};
        set_order(parse_order(text));
        presses = 0;
      }
    }
    last[k] = state;
  }
}

void setup() {
  pinMode(LAMP_PIN, OUTPUT); pinMode(LED_BUILTIN, OUTPUT);
  pinMode(BUTTON_R, INPUT_PULLUP); pinMode(BUTTON_Y, INPUT_PULLUP); pinMode(BUTTON_B, INPUT_PULLUP);
  lamp(false);
  Serial.begin(115200);
  Serial.println("SAUVC green lamp ready: ORDER R-B-Y | STOP | TEST");
}

void loop() {
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\n') { handle_line(line); line = ""; } else if (line.length() < 40) line += c;
  }
  poll_buttons();
  unsigned long now = millis();
  if (test_mode) lamp(((now / 1000) % 2) == 0);
  else if (order_index < 0) lamp(false);
  else lamp(frame[((now - frame_start) / BIT_MS) % 12] != 0);
}
