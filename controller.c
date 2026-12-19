
#include <ArduinoBLE.h>
#include <Arduino_BMI270_BMM150.h>
#include <math.h>

BLEService sensorService("180C");
BLECharacteristic sensorCharacteristic("2A56", BLERead | BLENotify, 12);
BLECharacteristic modeCharacteristic("2A57", BLEWrite | BLEWriteWithoutResponse, 1);

uint8_t gameMode = 0;

const int BUTTON_PIN_1 = 4;
const int BUTTON_PIN_2 = 6;

const String ALLOWED_DEVICE = "c3:2d:f6:23:a6:70";

const unsigned long DEBOUNCE_MS = 30;
const unsigned long MIN_SEND_MS = 20;
const unsigned long MOVEMENT_COOLDOWN = 300;

const float GYRO_TILT_THRESHOLD = 180.0;
const float GYRO_RESET_THRESHOLD = 60.0;

const float SWING_THRESHOLD = 0.20;
const float SWING_RESET_THRESHOLD = 0.08;

const float FILTER_ALPHA = 0.25;

const bool PRINT_DATA = true;

float accelX = 0, accelY = 0, accelZ = 0;
float gyroX = 0, gyroY = 0, gyroZ = 0;

float filteredGyroX = 0;
float filteredAccelY = 0;

float previousFilteredAccelY = 0;

float gyroOffsetX = 0;


// ----------------------------------
// BUTTON 1 VARIABLES
// ----------------------------------

bool button1Pressed = false;
bool button1LastReading = false;
bool button1LastState = false;

bool pendingButton1 = false;

unsigned long button1LastChange = 0;


// ----------------------------------
// BUTTON 2 VARIABLES
// ----------------------------------

bool button2Pressed = false;
bool button2LastReading = false;
bool button2LastState = false;

bool pendingButton2 = false;

unsigned long button2LastChange = 0;


// ----------------------------------
// MOVEMENT VARIABLES
// ----------------------------------

unsigned long lastMovement = 0;
unsigned long lastSend = 0;

bool wasConnected = false;

bool rotationReady = true;
bool swingReady = true;

// Ignore the twist back to center after a rotation
const unsigned long RETURN_IGNORE_MS = 800;
int lastRotateDir = 0;
unsigned long lastRotateTime = 0;

// Last command, repeated in the regular updates so a busy console can't miss it
int lastCommand = 0;

// Counts button 2 presses (0-63, wraps around). Sent in every packet, so the
// console sees every press even if it was busy while the button was down.
uint8_t button2Count = 0;

int movementCommand = 0;

uint16_t eventId = 0;


// ----------------------------------
// BUTTON 1
// ----------------------------------

bool readButton1() {
  bool reading = (digitalRead(BUTTON_PIN_1) == LOW);

  if (reading != button1LastReading) {
    button1LastReading = reading;
    button1LastChange = millis();
  }

  if (reading != button1Pressed &&
      millis() - button1LastChange >= DEBOUNCE_MS) {
    button1Pressed = reading;
  }

  return button1Pressed;
}


// ----------------------------------
// BUTTON 2
// ----------------------------------

bool readButton2() {
  bool reading = (digitalRead(BUTTON_PIN_2) == LOW);

  if (reading != button2LastReading) {
    button2LastReading = reading;
    button2LastChange = millis();
  }

  if (reading != button2Pressed &&
      millis() - button2LastChange >= DEBOUNCE_MS) {
    button2Pressed = reading;
  }

  return button2Pressed;
}


// ----------------------------------
// GYRO CALIBRATION
// ----------------------------------

void calibrateGyro() {
  Serial.println("Keep controller still. Calibrating...");

  float totalGyroX = 0;
  int samples = 0;

  while (samples < 200) {
    if (IMU.gyroscopeAvailable()) {
      float x, y, z;

      IMU.readGyroscope(x, y, z);

      totalGyroX += x;
      samples++;
    }

    BLE.poll();
  }

  gyroOffsetX = totalGyroX / samples;

  Serial.print("Gyro offset: ");
  Serial.println(gyroOffsetX);
}


// ----------------------------------
// BLE PACKET
// ----------------------------------

int lastPrintedCommand = -1;

void sendPacket(int command) {
  int16_t packet[6];

  packet[0] = (int16_t)roundf(accelY * 1000);
  packet[1] = (int16_t)roundf(accelX * 1000);
  packet[2] = (int16_t)roundf(accelZ * 1000);

  packet[3] = (int16_t)roundf(gyroX * 10);

  // Low byte = command, bit 8 = button 1 held, bit 9 = button 2 held,
  // bits 10-15 = button 2 press counter
  uint16_t info = (uint16_t)(command & 0xFF)
                | (button1Pressed ? 0x100 : 0)
                | (button2Pressed ? 0x200 : 0)
                | ((uint16_t)(button2Count & 0x3F) << 10);
  packet[4] = (int16_t)info;
  packet[5] = (int16_t)eventId;

  sensorCharacteristic.writeValue(
    (byte*)packet,
    sizeof(packet)
  );

  lastSend = millis();

  if (PRINT_DATA && command != 0 && command != lastPrintedCommand) {
    lastPrintedCommand = command;
    Serial.print("Command: ");
    Serial.print(command);

    Serial.print(" Event: ");
    Serial.println(eventId);
  }
}


// ----------------------------------
// SETUP
// ----------------------------------

void setup() {
  Serial.begin(115200);

  pinMode(BUTTON_PIN_1, INPUT_PULLUP);
  pinMode(BUTTON_PIN_2, INPUT_PULLUP);

  if (!IMU.begin()) {
    Serial.println("IMU initialization failed!");
    while (1);
  }

  if (!BLE.begin()) {
    Serial.println("Bluetooth initialization failed!");
    while (1);
  }

  BLE.setLocalName("NanoIMU");
  BLE.setAdvertisedService(sensorService);

  sensorService.addCharacteristic(sensorCharacteristic);
  sensorService.addCharacteristic(modeCharacteristic);
  BLE.addService(sensorService);

  BLE.advertise();

  Serial.println("Tetris controller ready!");
  Serial.println("Advertising as NanoIMU...");

  calibrateGyro();

  while (!IMU.accelerationAvailable()) {
    BLE.poll();
  }

  IMU.readAcceleration(accelX, accelY, accelZ);

  filteredAccelY = accelY;
  previousFilteredAccelY = accelY;

  Serial.println("Controller calibrated!");
}


// ----------------------------------
// MAIN LOOP
// ----------------------------------

void loop() {
  BLE.poll();

  BLEDevice central = BLE.central();

  bool connected = central && central.connected();

  // Check allowed BLE device
  if (connected) {
    String connectedAddress = central.address();

    if (!connectedAddress.equalsIgnoreCase(ALLOWED_DEVICE)) {
      Serial.println("Unauthorized device detected!");

      BLE.disconnect();
      delay(100);
      BLE.advertise();

      wasConnected = false;
      return;
    }
  }

  if (connected && !wasConnected) {
    Serial.println("Receiver connected!");
  }

  if (wasConnected && !connected) {
    Serial.println("Disconnected. Advertising again...");
    BLE.advertise();

    pendingButton1 = false;
    pendingButton2 = false;
  }

  wasConnected = connected;

  if (modeCharacteristic.written()) {
    gameMode = modeCharacteristic.value()[0];
    Serial.print("Game mode: ");
    Serial.println(gameMode);
  }

  if (!connected) gameMode = 0;

  bool motionEnabled = (gameMode != 2);

  // Read both buttons
  readButton1();
  readButton2();


  // ----------------------------------
  // ACCELEROMETER
  // ----------------------------------

  if (IMU.accelerationAvailable()) {
    IMU.readAcceleration(accelX, accelY, accelZ);

    filteredAccelY =
      FILTER_ALPHA * accelY +
      (1.0 - FILTER_ALPHA) * filteredAccelY;
  }


  // ----------------------------------
  // GYROSCOPE
  // ----------------------------------

  if (IMU.gyroscopeAvailable()) {
    IMU.readGyroscope(gyroX, gyroY, gyroZ);

    gyroX -= gyroOffsetX;

    filteredGyroX =
      FILTER_ALPHA * gyroX +
      (1.0 - FILTER_ALPHA) * filteredGyroX;
  }

  if (!connected) {
    previousFilteredAccelY = filteredAccelY;
    return;
  }

  unsigned long currentTime = millis();

  movementCommand = 0;


  // ----------------------------------
  // RESET DETECTION
  // ----------------------------------

  if (fabs(filteredGyroX) < GYRO_RESET_THRESHOLD) {
    rotationReady = true;
  }

  float deltaY = filteredAccelY - previousFilteredAccelY;

  if (fabs(deltaY) < SWING_RESET_THRESHOLD) {
    swingReady = true;
  }


  // ----------------------------------
  // GLOBAL MOVEMENT COOLDOWN
  // ----------------------------------

  bool canMove =
    (currentTime - lastMovement >= MOVEMENT_COOLDOWN);


  // ----------------------------------
  // BUTTON DETECTION
  // ----------------------------------

  // Save new button presses
  if (button1Pressed && !button1LastState) {
    pendingButton1 = true;
  }

  if (button2Pressed && !button2LastState) {
    pendingButton2 = true;
    button2Count++;
  }

  // Update previous states
  button1LastState = button1Pressed;
  button2LastState = button2Pressed;

  // Execute pending presses when cooldown ends
  if (canMove) {

    if (pendingButton1) {
      movementCommand = 3;
      pendingButton1 = false;

      if (PRINT_DATA) {
        Serial.println("BUTTON 1 PRESSED!");
      }
    }

    else if (pendingButton2) {
      movementCommand = 6;
      pendingButton2 = false;

      if (PRINT_DATA) {
        Serial.println("BUTTON 2 PRESSED!");
      }
    }
  }


  // ----------------------------------
  // ROTATION DETECTION
  // ----------------------------------

  if (motionEnabled && canMove && movementCommand == 0 && rotationReady) {

    bool returning = (currentTime - lastRotateTime < RETURN_IGNORE_MS);

    if (filteredGyroX >= GYRO_TILT_THRESHOLD && !(returning && lastRotateDir == 2)) {
      movementCommand = 1;

      rotationReady = false;
      lastRotateDir = 1;
      lastRotateTime = currentTime;

      if (PRINT_DATA) {
        Serial.println("GYRO: ROTATE LEFT!");
      }
    }

    else if (filteredGyroX <= -GYRO_TILT_THRESHOLD && !(returning && lastRotateDir == 1)) {
      movementCommand = 2;

      rotationReady = false;
      lastRotateDir = 2;
      lastRotateTime = currentTime;

      if (PRINT_DATA) {
        Serial.println("GYRO: ROTATE RIGHT!");
      }
    }
  }


  // ----------------------------------
  // SWING DETECTION
  // ----------------------------------

  if (motionEnabled && canMove && movementCommand == 0 && swingReady) {

    if (deltaY <= -SWING_THRESHOLD) {
      movementCommand = 5;

      swingReady = false;

      if (PRINT_DATA) {
        Serial.println("SWING: MOVE LEFT!");
      }
    }

    else if (deltaY >= SWING_THRESHOLD) {
      movementCommand = 4;

      swingReady = false;

      if (PRINT_DATA) {
        Serial.println("SWING: MOVE RIGHT!");
      }
    }
  }


  // ----------------------------------
  // REGISTER AND SEND MOVEMENT
  // ----------------------------------

  if (movementCommand != 0) {
    lastMovement = currentTime;

    eventId++;
    lastCommand = movementCommand;
    lastPrintedCommand = -1;

    sendPacket(movementCommand);
  }

  else if (currentTime - lastSend >= MIN_SEND_MS) {
    sendPacket(lastCommand);
  }

  previousFilteredAccelY = filteredAccelY;


  // ----------------------------------
  // PRINT SENSOR DATA
  // ----------------------------------

  static unsigned long lastPrint = 0;

  if (PRINT_DATA && currentTime - lastPrint >= 100) {
    lastPrint = currentTime;

    // Serial.print("Accel Y: ");
    // Serial.print(filteredAccelY, 3);

    // Serial.print(" | Gyro X: ");
    // Serial.print(filteredGyroX, 2);

    // Serial.print(" | Delta Y: ");
    // Serial.print(deltaY, 3);

    // Serial.print(" | Command: ");
    // Serial.println(movementCommand);
  }
}
