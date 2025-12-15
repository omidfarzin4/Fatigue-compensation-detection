// void setup() {
//   // put your setup code here, to run once:

// }

// void loop() {
//   // put your main code here, to run repeatedly:

// }
/*
   Combined Calf Raise Monitoring System
   Collects: Force Plate (dual load cells), IMU, and EMG data
   Synchronizes all sensors for unified data collection
   + LED control based on ML predictions (waits for prediction = 1)
*/

#include <EEPROM.h>
#include <HX711_ADC.h>
#include "Modulino.h"
#include <WiFiS3.h>
#include <PubSubClient.h>

// WiFi and MQTT settings
const char* ssid = "Omid";
const char* password = "09028253838";
const char* mqtt_server = "broker.hivemq.com";
const int mqtt_port = 1883;

WiFiClient espClient;
PubSubClient client(espClient);

unsigned long lastMsg = 0;
const int publishInterval = 25;  // Publish every 25ms (40Hz)

// ========== LED CONFIGURATION ==========
const int LED_PIN = 13;  // Built-in LED
unsigned long ledOnTime = 0;
const unsigned long LED_DURATION = 10000;  // LED stays on for 10 seconds
bool ledState = false;
bool ledAutoOffEnabled = true;  // Enable/disable auto turn-off

// ========== LOAD CELL CONFIGURATION ==========
const int HX711_dout_left = 4;
const int HX711_sck_left = 5;
const int HX711_dout_right = 6;
const int HX711_sck_right = 7;

HX711_ADC LoadCell_Left(HX711_dout_left, HX711_sck_left);
HX711_ADC LoadCell_Right(HX711_dout_right, HX711_sck_right);

const int calVal_eepromAddress_left = 0;
const int calVal_eepromAddress_right = 4;

// ========== IMU CONFIGURATION ==========
ModulinoMovement movement;
float x, y, z;
float roll, pitch, yaw;

// ========== EMG CONFIGURATION ==========
const int EMG_PIN = A0;
int emg_value = 0;

// ========== TIMING CONFIGURATION ==========
const int SAMPLE_RATE = 25;
const unsigned long SAMPLE_INTERVAL = 1000 / SAMPLE_RATE;
unsigned long lastSampleTime = 0;

// ========== SYSTEM STATE ==========
enum SystemMode {
  MODE_CALIBRATION,
  MODE_STREAMING,
  MODE_IDLE
};

SystemMode currentMode = MODE_IDLE;
bool systemReady = false;

// ============= WiFi setup ==============
void setup_wifi() {
  delay(10);
  Serial.println();
  Serial.print("Connecting to ");
  Serial.println(ssid);

  if (WiFi.status() == WL_NO_MODULE) {
    Serial.println("Communication with WiFi module failed!");
    while (true);
  }

  while (WiFi.begin(ssid, password) != WL_CONNECTED) {
    delay(500);
    Serial.print(".");
  }

  Serial.println("");
  Serial.println("WiFi connected");
  Serial.println("IP address: ");
  Serial.println(WiFi.localIP());
}

// ============= MQTT Callback ==============
void callback(char* topic, byte* payload, unsigned int length) {
  Serial.print("Message arrived [");
  Serial.print(topic);
  Serial.print("] ");
  
  // Convert payload to string
  String message = "";
  for (int i = 0; i < length; i++) {
    message += (char)payload[i];
  }
  Serial.println(message);
  
  // Check if message is from ML prediction topic
  if (String(topic) == "ML/Prediction/OmidFarzin") {
    // Parse prediction value
    int prediction = message.toInt();
    
    // Only turn LED ON when prediction is 1
    if (prediction == 1) {
      if (!ledState) {  // Only log if LED was previously OFF
        Serial.println("# ML Prediction: 1 - LED ON");
      }
      digitalWrite(LED_PIN, HIGH);
      ledState = true;
      ledOnTime = millis();  // Reset timer
    } 
    // When prediction is 0, turn LED OFF (optional - remove if you want LED to stay on)
    else if (prediction == 0) {
      if (ledState && !ledAutoOffEnabled) {  // Only turn off if auto-off is disabled
        Serial.println("# ML Prediction: 0 - LED OFF");
        digitalWrite(LED_PIN, LOW);
        ledState = false;
      }
    }
  }
}

void reconnect() {
  while (!client.connected()) {
    Serial.print("Attempting MQTT connection...");
    String clientId = "ModulinoUnoR4-";
    clientId += String(random(0xffff), HEX);

    if (client.connect(clientId.c_str())) {
      Serial.println("Connected to MQTT");
      client.publish("modulino/status", "online");
      
      // Subscribe to ML prediction topic
      client.subscribe("ML/Prediction/OmidFarzin");
      Serial.println("Subscribed to ML/Prediction/OmidFarzin");
      Serial.println("Waiting for prediction = 1 to turn LED ON...");
      
      // Keep other subscriptions if needed
      client.subscribe("modulino/control");
    } else {
      Serial.print("failed, rc=");
      Serial.print(client.state());
      Serial.println(" try again in 5 seconds");
      delay(5000);
    }
  }
}

// ==========================
// Function declarations
void calibrateLoadCells();
void loadCalibrationFromEEPROM();
void showSystemInfo();
void printMenu();
void collectAndStreamData();
void publishToMQTT();
void handleSerialCommands();
void updateLED();

// ========== SETUP ==========
void setup() {
  Serial.begin(115200);
  delay(100);

  // Initialize LED pin (start with LED OFF)
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LOW);
  Serial.println("[OK] LED initialized on pin 13 (OFF - waiting for prediction)");

  setup_wifi();
  client.setServer(mqtt_server, mqtt_port);
  client.setCallback(callback);

  Serial.println("IoT system MQTT Publisher Started");
  Serial.println("Publishing to:");
  Serial.println("  - modulino/acceleration");
  Serial.println("  - modulino/gyroscope");
  Serial.println("  - EMG/Activation");
  Serial.println("  - Forceplate/Distribution");
  Serial.println("Subscribing to:");
  Serial.println("  - ML/Prediction/OmidFarzin");
  Serial.println("===========================================");
  Serial.println("Calf Raise Monitoring System");
  Serial.println("Force Plate + IMU + EMG + ML LED Control");
  Serial.println("===========================================");

  // Initialize Modulino and IMU
  Modulino.begin();
  movement.begin();
  Serial.println("[OK] IMU initialized");

  // Initialize Load Cells
  LoadCell_Left.begin();
  LoadCell_Right.begin();

  unsigned long stabilizingtime = 2000;
  boolean _tare = true;

  LoadCell_Left.start(stabilizingtime, _tare);
  LoadCell_Right.start(stabilizingtime, _tare);

  // Check for timeouts
  if (LoadCell_Left.getTareTimeoutFlag() || LoadCell_Left.getSignalTimeoutFlag()) {
    Serial.println("[ERROR] Left load cell timeout - check wiring!");
    while (1);
  }
  if (LoadCell_Right.getTareTimeoutFlag() || LoadCell_Right.getSignalTimeoutFlag()) {
    Serial.println("[ERROR] Right load cell timeout - check wiring!");
    while (1);
  }

  // Load calibration from EEPROM
  loadCalibrationFromEEPROM();
  Serial.println("[OK] Load cells initialized");

  // Initialize EMG
  pinMode(EMG_PIN, INPUT);
  Serial.println("[OK] EMG sensor initialized");

  Serial.println("===========================================");
  Serial.println("System ready!");
  printMenu();

  systemReady = true;
}

// ========== MAIN LOOP ==========
void loop() {
  // Update load cells continuously
  LoadCell_Left.update();
  LoadCell_Right.update();

  // Check WiFi connection
  if (WiFi.status() != WL_CONNECTED) {
    Serial.println("WiFi connection lost. Reconnecting...");
    setup_wifi();
  }

  if (!client.connected()) {
    reconnect();
  }
  client.loop();

  // Update LED state (auto turn off after duration if enabled)
  updateLED();

  // Handle serial commands
  handleSerialCommands();

  // Stream data at specified sample rate
  if (currentMode == MODE_STREAMING) {
    unsigned long currentTime = millis();
    if (currentTime - lastSampleTime >= SAMPLE_INTERVAL) {
      lastSampleTime = currentTime;
      collectAndStreamData();
      publishToMQTT();
    }
  }
}

// ========== LED UPDATE ==========
void updateLED() {
  // Auto turn off LED after duration (only if enabled)
  if (ledState && ledAutoOffEnabled && (millis() - ledOnTime >= LED_DURATION)) {
    digitalWrite(LED_PIN, LOW);
    ledState = false;
    Serial.println("# LED auto-off after 10 seconds");
  }
}

// ========== DATA COLLECTION ==========
void collectAndStreamData() {
  // Update IMU
  movement.update();
  x = movement.getX();
  y = movement.getY();
  z = movement.getZ();
  roll = movement.getRoll();
  pitch = movement.getPitch();
  yaw = movement.getYaw();

  // Read Force Plate
  float leftForce = LoadCell_Left.getData();
  float rightForce = LoadCell_Right.getData();
  float totalForce = leftForce + rightForce;

  // Read EMG
  emg_value = analogRead(EMG_PIN);

  // Output in CSV format for easy parsing
  Serial.print(millis());
  Serial.print(",");
  Serial.print(leftForce, 2);
  Serial.print(",");
  Serial.print(rightForce, 2);
  Serial.print(",");
  Serial.print(totalForce, 2);
  Serial.print(",");
  Serial.print(x, 3);
  Serial.print(",");
  Serial.print(y, 3);
  Serial.print(",");
  Serial.print(z, 3);
  Serial.print(",");
  Serial.print(roll, 1);
  Serial.print(",");
  Serial.print(pitch, 1);
  Serial.print(",");
  Serial.print(yaw, 1);
  Serial.print(",");
  Serial.println(emg_value);
}

// ========== MQTT PUBLISHING ==========
void publishToMQTT() {
  unsigned long now = millis();
  if (now - lastMsg > publishInterval) {
    lastMsg = now;

    // Publish acceleration data
    String accelData = String(x, 3) + "," + String(y, 3) + "," + String(z, 3);
    client.publish("modulino/acceleration", accelData.c_str());

    // Publish gyroscope data
    String gyroData = String(roll, 1) + "," + String(pitch, 1) + "," + String(yaw, 1);
    client.publish("modulino/gyroscope", gyroData.c_str());

    // Publish EMG signal
    String EMGData = String(emg_value, 3);
    client.publish("EMG/Activation", EMGData.c_str());

    // Publish Force plate data
    float leftForce = LoadCell_Left.getData();
    float rightForce = LoadCell_Right.getData();
    float totalForce = leftForce + rightForce;
    String ForceData = String(leftForce, 1) + "," + String(rightForce, 1) + "," + String(totalForce, 1);
    client.publish("Forceplate/Distribution", ForceData.c_str());
  }
}

// ========== SERIAL COMMAND HANDLER ==========
void handleSerialCommands() {
  if (Serial.available() > 0) {
    char cmd = Serial.read();

    switch (cmd) {
      case 's':  // Start streaming
        currentMode = MODE_STREAMING;
        lastSampleTime = millis();
        Serial.println("# STREAMING STARTED");
        Serial.println("# timestamp,left_force,right_force,total_force,ax,ay,az,gx,gy,gz,emg");
        break;

      case 'x':  // Stop streaming
        currentMode = MODE_IDLE;
        Serial.println("# STREAMING STOPPED");
        printMenu();
        break;

      case 't':  // Tare load cells
        LoadCell_Left.tareNoDelay();
        LoadCell_Right.tareNoDelay();
        Serial.println("# Taring load cells...");
        delay(500);
        Serial.println("# Tare complete");
        break;

      case 'c':  // Calibrate load cells
        currentMode = MODE_CALIBRATION;
        calibrateLoadCells();
        currentMode = MODE_IDLE;
        printMenu();
        break;

      case 'l':  // Load calibration
        loadCalibrationFromEEPROM();
        break;

      case 'i':  // Show info
        showSystemInfo();
        break;

      case 'h':  // Help
        printMenu();
        break;
        
      case 'o':  // Manual LED ON
        digitalWrite(LED_PIN, HIGH);
        ledState = true;
        ledOnTime = millis();
        Serial.println("# LED manually turned ON");
        break;
        
      case 'f':  // Manual LED OFF
        digitalWrite(LED_PIN, LOW);
        ledState = false;
        Serial.println("# LED manually turned OFF");
        break;
        
      case 'a':  // Toggle auto-off
        ledAutoOffEnabled = !ledAutoOffEnabled;
        Serial.print("# LED auto-off: ");
        Serial.println(ledAutoOffEnabled ? "ENABLED" : "DISABLED");
        break;
    }
  }
}

// ========== CALIBRATION FUNCTION ==========
void calibrateLoadCells() {
  Serial.println("# ========== CALIBRATION MODE ==========");
  Serial.println("# Step 1: Remove all weight from force plate");
  Serial.println("# Send 't' to tare");
  
  // Clear serial buffer
  while (Serial.available() > 0) {
    Serial.read();
  }
  
  boolean _resume = false;
  while (!_resume) {
    if (Serial.available() > 0) {
      char inByte = Serial.read();
      while (Serial.available() > 0) {
        Serial.read();
      }
      
      if (inByte == 't') {
        Serial.println("# Taring...");
        
        // Use BLOCKING tare instead
        LoadCell_Left.tare();
        LoadCell_Right.tare();
        
        Serial.println("# Tare complete!");
        _resume = true;
      }
    }
  }
  
  delay(100);
  
  Serial.println("# Step 2: Place known mass in CENTER of plate");
  Serial.println("# Enter mass value (e.g., 100.0):");
  
  float known_mass = 0;
  _resume = false;
  while (!_resume) {
    LoadCell_Left.update();
    LoadCell_Right.update();
    
    if (Serial.available() > 0) {
      known_mass = Serial.parseFloat();
      while (Serial.available() > 0) {
        Serial.read();
      }
      
      if (known_mass > 0) {
        Serial.print("# Known mass: ");
        Serial.println(known_mass);
        _resume = true;
      } else {
        Serial.println("# Invalid mass. Please enter a positive number:");
      }
    }
  }
  
  LoadCell_Left.refreshDataSet();
  LoadCell_Right.refreshDataSet();
  
  float expected_per_side = known_mass / 2.0;
  float newCal_left = LoadCell_Left.getNewCalibration(expected_per_side);
  float newCal_right = LoadCell_Right.getNewCalibration(expected_per_side);
  
  Serial.println("# New calibration values:");
  Serial.print("# Left: ");
  Serial.println(newCal_left);
  Serial.print("# Right: ");
  Serial.println(newCal_right);
  Serial.println("# Save to EEPROM? (y/n)");
  
  while (Serial.available() > 0) {
    Serial.read();
  }
  delay(100);
  
  _resume = false;
  while (!_resume) {
    if (Serial.available() > 0) {
      char inByte = Serial.read();
      while (Serial.available() > 0) {
        Serial.read();
      }
      
      if (inByte == 'y' || inByte == 'Y') {
        EEPROM.put(calVal_eepromAddress_left, newCal_left);
        EEPROM.put(calVal_eepromAddress_right, newCal_right);
        Serial.println("# Calibration saved!");
        _resume = true;
      } else if (inByte == 'n' || inByte == 'N') {
        Serial.println("# Calibration not saved");
        _resume = true;
      } else {
        Serial.println("# Please enter 'y' or 'n'");
      }
    }
  }
  Serial.println("# ========== CALIBRATION COMPLETE ==========");
}

void loadCalibrationFromEEPROM() {
  float calValue_left, calValue_right;

  EEPROM.get(calVal_eepromAddress_left, calValue_left);
  EEPROM.get(calVal_eepromAddress_right, calValue_right);

  if (calValue_left != 0 && calValue_right != 0) {
    LoadCell_Left.setCalFactor(calValue_left);
    LoadCell_Right.setCalFactor(calValue_right);
    Serial.print("# Calibration loaded - Left: ");
    Serial.print(calValue_left);
    Serial.print(", Right: ");
    Serial.println(calValue_right);
  } else {
    Serial.println("# No valid calibration in EEPROM - using defaults");
    LoadCell_Left.setCalFactor(1.0);
    LoadCell_Right.setCalFactor(1.0);
  }
}

// ========== SYSTEM INFO ==========
void showSystemInfo() {
  Serial.println("# ========== SYSTEM INFO ==========");
  Serial.print("# Sample Rate: ");
  Serial.print(SAMPLE_RATE);
  Serial.println(" Hz");
  Serial.print("# Sample Interval: ");
  Serial.print(SAMPLE_INTERVAL);
  Serial.println(" ms");
  Serial.print("# Left Cal Factor: ");
  Serial.println(LoadCell_Left.getCalFactor());
  Serial.print("# Right Cal Factor: ");
  Serial.println(LoadCell_Right.getCalFactor());
  Serial.print("# EMG Pin: A");
  Serial.println(EMG_PIN - A0);
  Serial.print("# LED Pin: ");
  Serial.println(LED_PIN);
  Serial.print("# LED State: ");
  Serial.println(ledState ? "ON" : "OFF");
  Serial.print("# LED Auto-off: ");
  Serial.println(ledAutoOffEnabled ? "ENABLED (10s)" : "DISABLED");
  Serial.println("# ==================================");
}

void printMenu() {
  Serial.println("# ========== COMMANDS ==========");
  Serial.println("# s - Start streaming data");
  Serial.println("# x - Stop streaming");
  Serial.println("# t - Tare load cells");
  Serial.println("# c - Calibrate load cells");
  Serial.println("# l - Load calibration from EEPROM");
  Serial.println("# i - Show system info");
  Serial.println("# o - Turn LED ON manually");
  Serial.println("# f - Turn LED OFF manually");
  Serial.println("# a - Toggle LED auto-off");
  Serial.println("# h - Show this menu");
  Serial.println("# ================================");
}