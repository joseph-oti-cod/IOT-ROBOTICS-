/*
  ==========================================
  WVI - WIRELESS VISION INTERFACE
  VERSION 3.0
  ==========================================

  Multi-key control using a 4-bit command.

  LED assignments:
  D4 = Forward
  D5 = Reverse
  D6 = Right
  D7 = Left

  Serial protocol:
  Each character is a hexadecimal bitmask.

  Bit 0 (1) = Forward
  Bit 1 (2) = Reverse
  Bit 2 (4) = Right
  Bit 3 (8) = Left

  Examples:
  0 = Stop
  1 = Forward
  4 = Right
  5 = Forward + Right
  9 = Forward + Left
*/

const uint8_t LED_FORWARD = 4;
const uint8_t LED_REVERSE = 5;
const uint8_t LED_RIGHT = 6;
const uint8_t LED_LEFT = 7;

void applyMovement(uint8_t state) {

  digitalWrite(LED_FORWARD,
               (state & 0x01) ? HIGH : LOW);

  digitalWrite(LED_REVERSE,
               (state & 0x02) ? HIGH : LOW);

  digitalWrite(LED_RIGHT,
               (state & 0x04) ? HIGH : LOW);

  digitalWrite(LED_LEFT,
               (state & 0x08) ? HIGH : LOW);
}

void setup() {

  pinMode(LED_FORWARD, OUTPUT);
  pinMode(LED_REVERSE, OUTPUT);
  pinMode(LED_RIGHT, OUTPUT);
  pinMode(LED_LEFT, OUTPUT);

  applyMovement(0);

  Serial.begin(9600);
}

void loop() {

  if (Serial.available() > 0) {

    char command = Serial.read();

    uint8_t state;

    if (command >= '0' && command <= '9') {
      state = command - '0';
      applyMovement(state);
    }

    else if (command >= 'A' && command <= 'F') {
      state = command - 'A' + 10;
      applyMovement(state);
    }
  }
}
