  // Pin Definitions
const int JOYSTICK_SW_PIN = 2; // Joystick button pin
const int RED_PIN = 10;         // RGB Red pin
const int GREEN_PIN = 9;      // RGB Green pin
const int BLUE_PIN = 11;       // RGB Blue pin

// Mixed Color Value Definitions (0 to 255)
// Adjust these to tweak your custom color blend!
const int RED_VAL = 192;   // Red brightness
const int GREEN_VAL = 63; // Green brightness
const int BLUE_VAL = 111;  // Blue brightness

bool lightOn = false; // Tracks whether light is ON or OFF

void setup() {
  pinMode(JOYSTICK_SW_PIN, INPUT_PULLUP);
  
  pinMode(RED_PIN, OUTPUT);
  pinMode(GREEN_PIN, OUTPUT);
  pinMode(BLUE_PIN, OUTPUT);
  
  // Start OFF
  setRGB(0, 0, 0);
}

void loop() {
  // Check if joystick button is pushed DOWN
  if (digitalRead(JOYSTICK_SW_PIN) == LOW) {
    
    // Toggle state
    lightOn = !lightOn;
    
    // Set color output
    if (lightOn) {
      setRGB(RED_VAL, GREEN_VAL, BLUE_VAL); // Mixed custom color
    } else {
      setRGB(0, 0, 0);                       // OFF
    }
    
    // Wait for button release
    while (digitalRead(JOYSTICK_SW_PIN) == LOW) {
      delay(10);
    }
    delay(50); // Debounce
  }
}

// Function using PWM (analogWrite) for smooth color mixing
void setRGB(int r, int g, int b) {
  analogWrite(RED_PIN, r);
  analogWrite(GREEN_PIN, g);
  analogWrite(BLUE_PIN, b);
}