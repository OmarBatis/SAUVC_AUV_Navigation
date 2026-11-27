// Top-side flare-order transmitter (starting zone): ESP32 + H-bridge + potted piezo disc.
//
// NOT COMPILED IN THIS REPOSITORY (Arduino-ESP32 core 2.x). Protocol = firmware/hydrophone/ook_rx.h:
// 38 kHz carrier, on/off keyed, 50 bit/s, idle off, start bit on, 8 data bits LSB first, stop off.
// The operator types the order (e.g. R-B-Y) on the USB serial console after the Navigation
// task; the sketch builds "$SAUVC,ORDER,R-B-Y*hh\n" (XOR checksum, same as
// auv_autonomy/comms.py) and repeats it 5 times. Hardware: GPIO 25/26 -> DRV8871 (or two
// MOSFET half bridges) driving a 20-30 mm piezo disc potted in polyurethane, 12-24 V supply;
// a series inductor tuned to the disc capacitance at 38 kHz raises the voltage swing.
const int PIN_A = 25, PIN_B = 26, CARRIER = 38000, BIT_MS = 20;

void carrier(bool on) {
  if (on) { ledcWrite(0, 128); ledcWrite(1, 128); }      // complementary 50 % square waves
  else { ledcWrite(0, 0); ledcWrite(1, 0); }
}

void send_byte(uint8_t c) {
  carrier(true); delay(BIT_MS);                           // start bit
  for (int i = 0; i < 8; ++i) { carrier((c >> i) & 1); delay(BIT_MS); }
  carrier(false); delay(BIT_MS);                          // stop bit
}

void send_order(const String &order) {
  String body = "SAUVC,ORDER," + order;
  uint8_t sum = 0;
  for (char c : body) sum ^= (uint8_t)c;
  char tail[6];
  snprintf(tail, sizeof tail, "*%02X\n", sum);
  String frame = "$" + body + tail;
  for (int r = 0; r < 5; ++r) { for (char c : frame) send_byte((uint8_t)c); delay(200); }
}

void setup() {
  Serial.begin(115200);
  ledcSetup(0, CARRIER, 8); ledcAttachPin(PIN_A, 0);
  ledcSetup(1, CARRIER, 8); ledcAttachPin(PIN_B, 1);
  GPIO.func_out_sel_cfg[PIN_B].inv_sel = 1;              // invert B: full-bridge drive
  carrier(false);
  Serial.println("type the order, e.g. R-B-Y");
}

void loop() {
  if (Serial.available()) {
    String order = Serial.readStringUntil('\n');
    order.trim();
    order.toUpperCase();
    if (order.length() == 5) { send_order(order); Serial.println("sent " + order); }
  }
}
