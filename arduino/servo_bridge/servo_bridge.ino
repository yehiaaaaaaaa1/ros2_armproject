#include <Servo.h>

Servo servoLR;  // joint1: Left / Right
Servo servoUD;  // joint2: Up / Down

// Change these if your servo signal wires are on different pins
const int PIN_LR = 9;
const int PIN_UD = 10;

bool ledState = false;

void setup() {
  pinMode(LED_BUILTIN, OUTPUT);
  Serial.begin(115200);
  Serial.setTimeout(50);

  servoLR.attach(PIN_LR);
  servoUD.attach(PIN_UD);

  // --- STARTUP HARDWARE SELF-TEST ---
  // Both servos should visibly sweep as soon as upload finishes or Reset is pressed.
  Serial.println("Starting servo self-test...");
  servoLR.write(90);
  servoUD.write(90);
  delay(700);

  servoLR.write(45);
  servoUD.write(45);
  delay(700);

  servoLR.write(135);
  servoUD.write(135);
  delay(700);

  servoLR.write(90);
  servoUD.write(90);
  Serial.println("READY. Send: degLR,degUD (example: 45,135)");
}

void loop() {
  if (Serial.available() > 0) {
    String line = Serial.readStringUntil('\n');
    line.trim();
    int commaIndex = line.indexOf(',');

    if (commaIndex > 0) {
      int degLR = constrain(line.substring(0, commaIndex).toInt(), 0, 180);
      int degUD = constrain(line.substring(commaIndex + 1).toInt(), 0, 180);

      servoLR.write(degLR);
      servoUD.write(degUD);

      // Toggle onboard 'L' LED to prove a valid command was received
      ledState = !ledState;
      digitalWrite(LED_BUILTIN, ledState ? HIGH : LOW);

      Serial.print("MOVED -> LR:");
      Serial.print(degLR);
      Serial.print(" UD:");
      Serial.println(degUD);
    }
  }
}