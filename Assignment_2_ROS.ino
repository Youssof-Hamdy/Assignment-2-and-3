#include <Servo.h>

constexpr int NUM_SERVOS = 4;
constexpr int SERVO_PINS[NUM_SERVOS] = {3, 5, 6, 9};  // PWM pins for joint1..joint4
constexpr long BAUD_RATE = 115200;

Servo servos[NUM_SERVOS];
int currentAngles[NUM_SERVOS] = {90, 90, 90, 90};

void applyAngles(const int angles[NUM_SERVOS]) {
  for (int i = 0; i < NUM_SERVOS; ++i) {
    int clamped = constrain(angles[i], 0, 180);
    currentAngles[i] = clamped;
    servos[i].write(clamped);
  }
}

bool parseAngleLine(const String& line, int outAngles[NUM_SERVOS]) {
  int startIdx = 0;
  for (int i = 0; i < NUM_SERVOS; ++i) {
    int commaIdx = line.indexOf(',', startIdx);
    String token;

    if (i < NUM_SERVOS - 1) {
      if (commaIdx == -1) {
        return false;
      }
      token = line.substring(startIdx, commaIdx);
      startIdx = commaIdx + 1;
    } else {
      if (commaIdx != -1) {
        return false;
      }
      token = line.substring(startIdx);
    }

    token.trim();
    if (token.length() == 0) {
      return false;
    }

    // Ensure every character is an optional +/- sign or digit
    int digitStart = 0;
    if (token.charAt(0) == '-' || token.charAt(0) == '+') {
      if (token.length() == 1) {
        return false;
      }
      digitStart = 1;
    }
    for (int c = digitStart; c < token.length(); ++c) {
      if (!isDigit(token.charAt(c))) {
        return false;
      }
    }

    outAngles[i] = token.toInt();
  }
  return true;
}

void setup() {
  Serial.begin(BAUD_RATE);
  Serial.setTimeout(100);

  for (int i = 0; i < NUM_SERVOS; ++i) {
    servos[i].attach(SERVO_PINS[i]);
    servos[i].write(currentAngles[i]);
  }

  Serial.println("READY: Send 4 comma-separated angles (0..180), e.g. 90,107,79,90");
}

void loop() {
  if (Serial.available() > 0) {
    String incoming = Serial.readStringUntil('\n');
    incoming.trim();

    if (incoming.length() == 0) {
      return;
    }

    int parsed[NUM_SERVOS];
    if (parseAngleLine(incoming, parsed)) {
      applyAngles(parsed);
      Serial.print("OK: ");
      for (int i = 0; i < NUM_SERVOS; ++i) {
        Serial.print(currentAngles[i]);
        if (i < NUM_SERVOS - 1) {
          Serial.print(",");
        }
      }
      Serial.println();
    } else {
      Serial.print("ERR: Expected 4 ints (a,b,c,d), got: ");
      Serial.println(incoming);
    }
  }
}