// Pin Definitions
const int JOYSTICK_SW_PIN = 2; // Digital pin connected to Joystick push-button (SW)
const int LASER_PIN = 8;       // Digital pin connected to Laser Signal pin

void setup() {
  // Set joystick button pin as input using Arduino's built-in pull-up resistor.
  // Unpressed = HIGH, Pressed = LOW.
  pinMode(JOYSTICK_SW_PIN, INPUT_PULLUP);
  
  // Set laser pin as output
  pinMode(LASER_PIN, OUTPUT);
  
  // Ensure laser starts OFF
  digitalWrite(LASER_PIN, LOW);
}

void loop() {
  // Read button state
  int buttonState = digitalRead(JOYSTICK_SW_PIN);

  // If button is pressed down (LOW due to pull-up)
  if (buttonState == LOW) {
    digitalWrite(LASER_PIN, HIGH); // Turn laser ON
  } else {
    digitalWrite(LASER_PIN, LOW);  // Turn laser OFF
  }
}