/*
 * REACTION-TIME EXTENSION SYSTEM FOR NIGHT-TIME ANIMAL HAZARDS
 * Author: Project Team
 * Date: 2026
 * 
 * Description: Multi-sensor fusion system to detect stationary animals
 * on highways at night and activate early warning LEDs for drivers.
 * 
 * Hardware:
 * - Arduino Uno/Nano
 * - PIR Sensor (HC-SR501) or Thermal Sensor (MLX90614)
 * - 2x Ultrasonic Sensors (HC-SR04)
 * - Vibration Sensor (SW-420)
 * - LDR (Light Sensor)
 * - Temperature Sensor (DS18B20) - Optional
 * - Relay/MOSFET modules for LED control
 */

// ==================== PIN DEFINITIONS ====================

// Sensor Input Pins
#define PIR_SENSOR_PIN       2    // PIR motion/heat sensor
#define VIBRATION_PIN        3    // SW-420 vibration sensor (Digital)
#define LDR_PIN             A0    // Light dependent resistor (Analog)
#define TEMP_SENSOR_PIN     A1    // DS18B20 or analog temp sensor (Optional)

// Ultrasonic Sensors
#define TRIG_LEFT            4    // Left ultrasonic trigger
#define ECHO_LEFT            5    // Left ultrasonic echo
#define TRIG_RIGHT           6    // Right ultrasonic trigger
#define ECHO_RIGHT           7    // Right ultrasonic echo

// Output Control Pins
#define LED_STUD_1           8    // First LED road stud
#define LED_STUD_2           9    // Second LED road stud
#define LED_STUD_3          10    // Third LED road stud
#define LED_STRIP           11    // Roadside LED strip
#define BUZZER_PIN          12    // Buzzer for demo/testing
#define STATUS_LED          13    // Arduino built-in LED for status

// Optional Communication
// #define WIRELESS_CE       A2
// #define WIRELESS_CSN      A3

// ==================== CONFIGURATION PARAMETERS ====================

// Detection Thresholds
#define NIGHT_THRESHOLD     500   // LDR value below which it's considered night (0-1023)
#define MIN_DETECTION_DIST   50   // Minimum distance in cm to consider (ignore very close objects)
#define MAX_DETECTION_DIST  300   // Maximum detection distance in cm
#define OBJECT_WIDTH_MIN     80   // Minimum width in cm (filters small objects)
#define TEMP_THRESHOLD       25   // Minimum ambient temp for PIR activation

// Timing Parameters
#define SENSOR_SCAN_INTERVAL    500    // Scan sensors every 500ms
#define VIBRATION_CHECK_TIME   2000    // Check vibration for 2 seconds
#define WARNING_DURATION      10000    // Keep warnings on for 10 seconds
#define DEBOUNCE_DELAY          100    // Debounce delay for sensors

// Detection Logic
#define CONSECUTIVE_DETECTIONS    3    // Number of consecutive detections needed
#define VIBRATION_QUIET_COUNT     5    // Number of quiet readings needed to confirm stationary

// ==================== GLOBAL VARIABLES ====================

// Sensor readings
int ldrValue = 0;
int pirValue = 0;
int vibrationValue = 0;
long distanceLeft = 0;
long distanceRight = 0;
float ambientTemp = 0;

// Detection state
bool isNightTime = false;
bool animalDetected = false;
bool warningActive = false;
int consecutiveDetections = 0;
int quietVibrationCount = 0;

// Timing variables
unsigned long lastScanTime = 0;
unsigned long warningStartTime = 0;
unsigned long vibrationCheckStart = 0;

// ==================== SETUP FUNCTION ====================

void setup() {
  // Initialize serial communication for debugging
  Serial.begin(9600);
  Serial.println("=== Animal Detection System Starting ===");
  
  // Configure input pins
  pinMode(PIR_SENSOR_PIN, INPUT);
  pinMode(VIBRATION_PIN, INPUT);
  pinMode(LDR_PIN, INPUT);
  
  // Configure ultrasonic pins
  pinMode(TRIG_LEFT, OUTPUT);
  pinMode(ECHO_LEFT, INPUT);
  pinMode(TRIG_RIGHT, OUTPUT);
  pinMode(ECHO_RIGHT, INPUT);
  
  // Configure output pins
  pinMode(LED_STUD_1, OUTPUT);
  pinMode(LED_STUD_2, OUTPUT);
  pinMode(LED_STUD_3, OUTPUT);
  pinMode(LED_STRIP, OUTPUT);
  pinMode(BUZZER_PIN, OUTPUT);
  pinMode(STATUS_LED, OUTPUT);
  
  // Turn off all outputs initially
  deactivateWarnings();
  
  // System initialization complete
  blinkStatusLED(3);
  Serial.println("System Ready. Monitoring...\n");
}

// ==================== MAIN LOOP ====================

void loop() {
  // Check if it's time to scan sensors
  if (millis() - lastScanTime >= SENSOR_SCAN_INTERVAL) {
    lastScanTime = millis();
    
    // Step 1: Check if it's nighttime
    checkNightTime();
    
    if (isNightTime) {
      digitalWrite(STATUS_LED, HIGH);  // Status LED on during night
      
      // Step 2: Scan for objects
      scanSensors();
      
      // Step 3: Process detection logic
      processDetection();
      
      // Step 4: Manage warning state
      manageWarnings();
      
    } else {
      digitalWrite(STATUS_LED, LOW);
      deactivateWarnings();
      resetDetectionState();
    }
  }
}

// ==================== SENSOR FUNCTIONS ====================

/**
 * Check if it's nighttime using LDR sensor
 */
void checkNightTime() {
  ldrValue = analogRead(LDR_PIN);
  isNightTime = (ldrValue < NIGHT_THRESHOLD);
  
  static bool prevNightState = false;
  if (isNightTime != prevNightState) {
    prevNightState = isNightTime;
    Serial.print("Light Level: ");
    Serial.print(ldrValue);
    Serial.print(" - ");
    Serial.println(isNightTime ? "NIGHT MODE" : "DAY MODE");
  }
}

/**
 * Read all sensors and get current values
 */
void scanSensors() {
  // Read PIR sensor
  pirValue = digitalRead(PIR_SENSOR_PIN);
  
  // Read ultrasonic sensors
  distanceLeft = getUltrasonicDistance(TRIG_LEFT, ECHO_LEFT);
  distanceRight = getUltrasonicDistance(TRIG_RIGHT, ECHO_RIGHT);
  
  // Read vibration sensor
  vibrationValue = digitalRead(VIBRATION_PIN);
  
  // Optional: Read temperature
  // ambientTemp = readTemperature();
}

/**
 * Measure distance using ultrasonic sensor
 */
long getUltrasonicDistance(int trigPin, int echoPin) {
  // Clear trigger pin
  digitalWrite(trigPin, LOW);
  delayMicroseconds(2);
  
  // Send 10us pulse
  digitalWrite(trigPin, HIGH);
  delayMicroseconds(10);
  digitalWrite(trigPin, LOW);
  
  // Read echo pulse
  long duration = pulseIn(echoPin, HIGH, 30000);  // 30ms timeout
  
  // Calculate distance in cm (speed of sound = 343 m/s)
  long distance = duration * 0.034 / 2;
  
  // Return 0 if out of range or invalid
  if (distance == 0 || distance > 400) {
    return 0;
  }
  
  return distance;
}

// ==================== DETECTION LOGIC ====================

/**
 * Main detection logic with multi-sensor fusion
 */
void processDetection() {
  bool currentDetection = false;
  
  // Condition 1: PIR detects heat signature
  bool heatDetected = (pirValue == HIGH);
  
  // Condition 2: Both ultrasonic sensors detect object in range
  bool objectInRange = (distanceLeft > MIN_DETECTION_DIST && 
                        distanceLeft < MAX_DETECTION_DIST &&
                        distanceRight > MIN_DETECTION_DIST && 
                        distanceRight < MAX_DETECTION_DIST);
  
  // Condition 3: Object width check (difference between sensors)
  int objectWidth = abs(distanceRight - distanceLeft);
  bool correctWidth = (objectWidth > OBJECT_WIDTH_MIN);
  
  // Combine conditions
  if (heatDetected && objectInRange) {
    currentDetection = true;
    
    // Increment consecutive detection counter
    consecutiveDetections++;
    
    // Print detection info
    if (consecutiveDetections == 1) {  // Only print on first detection
      Serial.println("\n--- OBJECT DETECTED ---");
      Serial.print("PIR: "); Serial.println(heatDetected ? "YES" : "NO");
      Serial.print("Distance Left: "); Serial.print(distanceLeft); Serial.println(" cm");
      Serial.print("Distance Right: "); Serial.print(distanceRight); Serial.println(" cm");
      Serial.print("Estimated Width: "); Serial.print(objectWidth); Serial.println(" cm");
    }
    
    // Check if object is stationary (no vibration)
    if (consecutiveDetections >= CONSECUTIVE_DETECTIONS) {
      checkIfStationary();
    }
    
  } else {
    // No detection, reset counter
    if (consecutiveDetections > 0) {
      consecutiveDetections = 0;
      quietVibrationCount = 0;
      Serial.println("Detection cleared.\n");
    }
  }
}

/**
 * Check if detected object is stationary by monitoring vibration
 */
void checkIfStationary() {
  // Read vibration sensor
  if (vibrationValue == LOW) {  // No vibration (object is still)
    quietVibrationCount++;
    
    if (quietVibrationCount >= VIBRATION_QUIET_COUNT) {
      // Confirmed: Object is stationary
      if (!animalDetected) {
        animalDetected = true;
        Serial.println("*** STATIONARY ANIMAL CONFIRMED ***");
        Serial.println("Activating warning system...\n");
        activateWarnings();
      }
    }
  } else {
    // Vibration detected - likely a vehicle
    quietVibrationCount = 0;
    if (animalDetected) {
      Serial.println("Movement detected - Likely vehicle. Clearing detection.");
      resetDetectionState();
    }
  }
}

// ==================== WARNING CONTROL ====================

/**
 * Activate all warning indicators
 */
void activateWarnings() {
  warningActive = true;
  warningStartTime = millis();
  
  // Progressive LED activation for visual effect
  digitalWrite(LED_STUD_1, HIGH);
  delay(100);
  digitalWrite(LED_STUD_2, HIGH);
  delay(100);
  digitalWrite(LED_STUD_3, HIGH);
  delay(100);
  digitalWrite(LED_STRIP, HIGH);
  
  // Buzzer for demo (short beep)
  tone(BUZZER_PIN, 2000, 200);
}

/**
 * Deactivate all warning indicators
 */
void deactivateWarnings() {
  digitalWrite(LED_STUD_1, LOW);
  digitalWrite(LED_STUD_2, LOW);
  digitalWrite(LED_STUD_3, LOW);
  digitalWrite(LED_STRIP, LOW);
  noTone(BUZZER_PIN);
  
  warningActive = false;
}

/**
 * Manage warning duration and auto-shutoff
 */
void manageWarnings() {
  if (warningActive) {
    // Check if warning duration has elapsed
    if (millis() - warningStartTime >= WARNING_DURATION) {
      Serial.println("Warning timeout - Deactivating.\n");
      deactivateWarnings();
      resetDetectionState();
    }
    
    // Also deactivate if object is no longer detected
    if (!animalDetected) {
      deactivateWarnings();
    }
  }
}

/**
 * Reset all detection state variables
 */
void resetDetectionState() {
  animalDetected = false;
  consecutiveDetections = 0;
  quietVibrationCount = 0;
}

// ==================== UTILITY FUNCTIONS ====================

/**
 * Blink status LED for system feedback
 */
void blinkStatusLED(int times) {
  for (int i = 0; i < times; i++) {
    digitalWrite(STATUS_LED, HIGH);
    delay(200);
    digitalWrite(STATUS_LED, LOW);
    delay(200);
  }
}

/**
 * Read temperature sensor (optional implementation)
 */
float readTemperature() {
  // For analog temp sensor (e.g., LM35)
  int reading = analogRead(TEMP_SENSOR_PIN);
  float voltage = reading * (5.0 / 1023.0);
  float tempC = voltage * 100.0;  // LM35: 10mV per degree
  return tempC;
  
  // For DS18B20, you would use OneWire library
  // Include proper DS18B20 reading code here
}

/**
 * Print current system status (for debugging)
 */
void printStatus() {
  Serial.println("=== SYSTEM STATUS ===");
  Serial.print("Night Mode: "); Serial.println(isNightTime ? "YES" : "NO");
  Serial.print("LDR Value: "); Serial.println(ldrValue);
  Serial.print("PIR: "); Serial.println(pirValue ? "ACTIVE" : "IDLE");
  Serial.print("Distance L/R: "); 
  Serial.print(distanceLeft); Serial.print(" / "); Serial.println(distanceRight);
  Serial.print("Vibration: "); Serial.println(vibrationValue ? "YES" : "NO");
  Serial.print("Warning: "); Serial.println(warningActive ? "ACTIVE" : "OFF");
  Serial.println("=====================\n");
}

// ==================== END OF CODE ====================
