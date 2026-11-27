const int JOYSTICK_SW_PIN = 2; // Joystick button pin
const int LASER_PIN = 8;       // Laser signal pin

bool laserOn = false;          // Tracks current laser state

void setup() {
  pinMode(JOYSTICK_SW_PIN, INPUT_PULLUP);
  pinMode(LASER_PIN, OUTPUT);
  digitalWrite(LASER_PIN, LOW); // Start OFF
}

void loop() {
  // Check if button is pushed DOWN
  if (digitalRead(JOYSTICK_SW_PIN) == LOW) {
    
    // Flip the state (OFF -> ON or ON -> OFF)
    laserOn = !laserOn;
    
    // Apply state to laser
    digitalWrite(LASER_PIN, laserOn ? HIGH : LOW);
    
    // Wait for button release + brief debounce before accepting next press
    while (digitalRead(JOYSTICK_SW_PIN) == LOW) {
      delay(10); // Wait right here while stick is still held down
    }
    delay(50);   // Extra debounce delay to filter mechanical noise
  }
}