#define TRIG_PIN 9 // TRIG pin
#define ECHO_PIN 8 // ECHO pin

#define NUM_SAMPLES 7
float filterArray[NUM_SAMPLES]; // array to store 7 data samples
float distance; // store the filtered distance

void setup() {
  Serial.begin(9600);

  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
}

void loop() {
  // 1. TAKE 7 MEASUREMENTS (~8ms per sample = ~56ms total)
  for (int sample = 0; sample < NUM_SAMPLES; sample++) {
    filterArray[sample] = ultrasonicMeasure();
    delay(8); // short delay to allow ultrasonic echoes to decay
  }

  // 2. SORT ARRAY (Ascending)
  for (int i = 0; i < NUM_SAMPLES - 1; i++) {
    for (int j = i + 1; j < NUM_SAMPLES; j++) {
      if (filterArray[i] > filterArray[j]) {
        float swap = filterArray[i];
        filterArray[i] = filterArray[j];
        filterArray[j] = swap;
      }
    }
  }

  // 3. TRIMMED MEAN FILTER
  // Drop lowest 2 (indices 0,1) and highest 2 (indices 5,6)
  // Average middle 3 samples (indices 2, 3, 4)
  double sum = 0;
  for (int sample = 2; sample < 5; sample++) {
    sum += filterArray[sample];
  }

  distance = sum / 3.0;

  // Print to Serial Plotter
  Serial.print("Filtered_Distance:");
  Serial.println(distance);

  // 4. TOP-OFF DELAY TO REACH EXACTLY ~100ms CYCLE TIME (10 Hz)
  delay(35); 
}

float ultrasonicMeasure() {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);

  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);

  // Set timeout to 15,000us (~2.5 meters max range) to prevent lagging at 10 Hz
  float duration_us = pulseIn(ECHO_PIN, HIGH, 15000);

  if (duration_us == 0) {
    return 0; // return 0 if out of range or timeout
  }

  return 0.017 * duration_us;
}