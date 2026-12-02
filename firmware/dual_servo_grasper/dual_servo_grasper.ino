#include <Arduino.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <STSServoDriver.h>
#include <Wire.h>

// Servo bus driver. The STS_servos library communicates through Serial1.
STSServoDriver servos;

// Waveshare's onboard 128x32 OLED display.
Adafruit_SSD1306 display(128, 32, &Wire, -1);

namespace Config {

// ESP32 UART configuration for the half-duplex servo interface board.
constexpr uint32_t MONITOR_BAUD = 115200;
constexpr uint32_t SERVO_BAUD = 1000000;
// Bound register reads so a disconnected servo cannot stall the main loop for
// the HardwareSerial default timeout.
constexpr uint32_t SERVO_READ_TIMEOUT_MS = 20;
// Waveshare "Servo Driver with ESP32" onboard bus-servo UART pins.
constexpr int SERVO_RX_PIN = 18;
constexpr int SERVO_TX_PIN = 19;

// Waveshare onboard OLED configuration.
constexpr int OLED_SDA_PIN = 21;
constexpr int OLED_SCL_PIN = 22;
constexpr uint8_t OLED_ADDRESS = 0x3C;

// Scan this inclusive ID range at startup. Waveshare servos normally use IDs
// below 20; increase MAX_SCAN_ID if your servo is configured above that range.
constexpr byte MIN_SCAN_ID = 0;
constexpr byte MAX_SCAN_ID = 20;

// Differential gripper geometry. Position 2048 is the calibrated 0-degree
// center for both servos. Each logical servo is hard-limited to +/-80 degrees.
// The jaw angle is the TOTAL included angle, so each jaw moves by half of it.
constexpr byte SERVO_COUNT = 2;
constexpr byte SERVO_IDS[SERVO_COUNT] = {1, 5};
constexpr int NEUTRAL_POSITION = 2048;
constexpr float COUNTS_PER_DEGREE = 4096.0f / 360.0f;

// Mechanical zero calibration placeholders, in signed degrees.
// Replace these values after measuring the installed gripper. A positive bias
// shifts that servo's complete logical range in the positive raw-position
// direction. For example, a +30-degree bias shifts the logical -80..+80
// safety envelope to physical angles -50..+110 degrees.
constexpr float SERVO_1_ZERO_BIAS_DEGREES = -20.0f;  // TODO: calibrate ID 1
constexpr float SERVO_5_ZERO_BIAS_DEGREES = 15.0f;  // TODO: calibrate ID 5
constexpr float SERVO_ZERO_BIASES_DEGREES[SERVO_COUNT] = {
    SERVO_1_ZERO_BIAS_DEGREES, SERVO_5_ZERO_BIAS_DEGREES};

constexpr float MIN_LOGICAL_SERVO_DEGREES = -80.0f;
constexpr float MAX_LOGICAL_SERVO_DEGREES = 80.0f;
constexpr float MIN_JAW_DEGREES = 0.0f;
constexpr float MAX_JAW_DEGREES = 160.0f;
constexpr float DEGREES_PER_RADIAN = 180.0f / PI;

// Speed is expressed in servo steps per second. Reduce this value for slower,
// gentler motion or increase it cautiously for faster motion.
constexpr int MOVEMENT_SPEED = 1500;
constexpr int MOVEMENT_SPEEDS[SERVO_COUNT] = {
    MOVEMENT_SPEED, MOVEMENT_SPEED};

// Stream both absolute encoder positions over USB serial at 20 Hz. Increase
// this interval to reduce bus/serial traffic or decrease it cautiously for a
// faster feedback rate.
constexpr uint32_t ENCODER_STREAM_INTERVAL_MS = 50;

// Valid programmable servo IDs are 1 through 253. ID 0xFE (254) is reserved
// for broadcast commands and must never be assigned to an individual servo.
constexpr byte MIN_PROGRAMMABLE_ID = 1;
constexpr byte MAX_PROGRAMMABLE_ID = 253;
constexpr size_t COMMAND_BUFFER_SIZE = 32;

}  // namespace Config

// Motion is enabled only when exactly IDs 1 and 5 are online. ID programming
// is enabled only when exactly one physical servo is connected.
bool motionEnabled = false;
bool idProgrammingEnabled = false;
bool displayReady = false;
byte activeServoId = 0;

// After both servos are verified, startup explicitly commands CLOSED. The ROS 2
// bridge sends a new 0 or 1 only when the Phantom button changes state.
bool commandReceived = false;
char lastCommand = '\0';
char commandBuffer[Config::COMMAND_BUFFER_SIZE] = {};
size_t commandLength = 0;
float currentCenterDegrees = 0.0f;
float currentJawDegrees = 0.0f;
uint32_t previousEncoderStreamMillis = 0;

void showDisplayStatus(const char* line1, const char* line2 = nullptr,
                       const char* line3 = nullptr) {
  if (!displayReady) {
    return;
  }

  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(0, 0);
  display.println(line1);
  if (line2 != nullptr) {
    display.println(line2);
  }
  if (line3 != nullptr) {
    display.println(line3);
  }
  display.display();
}

// Scan the bus and return how many servos replied. The first detected ID is
// saved so it can be reprogrammed when exactly one servo is connected.
uint8_t scanServoBus() {
  uint8_t servoCount = 0;

  Serial.printf("Scanning servo IDs %u through %u...\n",
                Config::MIN_SCAN_ID, Config::MAX_SCAN_ID);

  for (uint16_t id = Config::MIN_SCAN_ID; id <= Config::MAX_SCAN_ID; ++id) {
    if (servos.ping(static_cast<byte>(id))) {
      if (servoCount == 0) {
        activeServoId = static_cast<byte>(id);
      }
      ++servoCount;
      Serial.printf("Detected servo ID %u\n", id);
    }
  }

  return servoCount;
}

int logicalAngleToPosition(byte servoIndex, float logicalAngleDegrees) {
  // Apply the safety limit in logical gripper coordinates first. The zero bias
  // then translates the entire safe range without changing its 160-degree span.
  const float safeLogicalAngle = constrain(logicalAngleDegrees,
                                           Config::MIN_LOGICAL_SERVO_DEGREES,
                                           Config::MAX_LOGICAL_SERVO_DEGREES);
  const float calibratedPhysicalAngle =
      safeLogicalAngle + Config::SERVO_ZERO_BIASES_DEGREES[servoIndex];
  const float position =
      Config::NEUTRAL_POSITION +
      calibratedPhysicalAngle * Config::COUNTS_PER_DEGREE;
  return constrain(static_cast<int>(lroundf(position)), 0, 4095);
}

bool readAbsoluteEncoderPosition(byte servoId, int& position) {
  // STS_Servos 1.2.1 keeps its raw register reader private. Ping first so an
  // offline servo can still be represented by -1 instead of the position
  // getter's ambiguous failure value of zero.
  if (!servos.ping(servoId)) {
    return false;
  }

  position = servos.getCurrentPosition(servoId);
  return true;
}

void streamAbsoluteEncoderPositions() {
  if (!motionEnabled) {
    return;
  }

  const uint32_t now = millis();
  if (now - previousEncoderStreamMillis <
      Config::ENCODER_STREAM_INTERVAL_MS) {
    return;
  }
  previousEncoderStreamMillis = now;

  int servo1Position = -1;
  int servo5Position = -1;
  const bool servo1Read =
      readAbsoluteEncoderPosition(Config::SERVO_IDS[0], servo1Position);
  const bool servo5Read =
      readAbsoluteEncoderPosition(Config::SERVO_IDS[1], servo5Position);

  // Machine-readable format:
  // ENCODER,<ESP32 milliseconds>,<ID 1 counts>,<ID 5 counts>
  // A position of -1 means that servo did not answer this sample.
  Serial.printf("ENCODER,%lu,%d,%d\n", static_cast<unsigned long>(now),
                servo1Read ? servo1Position : -1,
                servo5Read ? servo5Position : -1);
}

void showPoseStatus(const char* title) {
  char centerLine[22];
  char jawLine[22];
  snprintf(centerLine, sizeof(centerLine), "Yaw: %+d deg",
           static_cast<int>(lroundf(currentCenterDegrees)));
  snprintf(jawLine, sizeof(jawLine), "Opening: %d deg",
           static_cast<int>(lroundf(currentJawDegrees)));
  showDisplayStatus(title, centerLine, jawLine);
}

void setGripperPoseDegrees(float requestedCenterDegrees,
                           float requestedJawDegrees) {
  // Centerline takes priority. Jaw opening is reduced, if necessary, so both
  // resulting logical servo angles remain inside the hard +/-80-degree
  // envelope: abs(center) + opening/2 <= 80 degrees.
  currentCenterDegrees = constrain(requestedCenterDegrees,
                                   Config::MIN_LOGICAL_SERVO_DEGREES,
                                   Config::MAX_LOGICAL_SERVO_DEGREES);
  currentJawDegrees = constrain(requestedJawDegrees,
                                Config::MIN_JAW_DEGREES,
                                Config::MAX_JAW_DEGREES);

  const float maximumOpeningAtCenter =
      2.0f *
      (Config::MAX_LOGICAL_SERVO_DEGREES - fabsf(currentCenterDegrees));
  currentJawDegrees = min(currentJawDegrees, maximumOpeningAtCenter);

  const float servoAngles[Config::SERVO_COUNT] = {
      currentCenterDegrees - currentJawDegrees / 2.0f,
      currentCenterDegrees + currentJawDegrees / 2.0f};
  const int targetPositions[Config::SERVO_COUNT] = {
      logicalAngleToPosition(0, servoAngles[0]),
      logicalAngleToPosition(1, servoAngles[1])};

  // SYNCWRITE places both targets in one bus packet, so both servos begin from
  // the same command instead of receiving separate sequential writes.
  servos.setTargetPositions(Config::SERVO_COUNT, Config::SERVO_IDS,
                            targetPositions, Config::MOVEMENT_SPEEDS);

  Serial.printf(
      "Pose: center=%.3f deg, opening=%.3f deg; "
      "ID1 logical=%.3f deg, bias=%+.3f deg (%d); "
      "ID5 logical=%.3f deg, bias=%+.3f deg (%d)\n",
      currentCenterDegrees, currentJawDegrees,
      servoAngles[0], Config::SERVO_ZERO_BIASES_DEGREES[0],
      targetPositions[0],
      servoAngles[1], Config::SERVO_ZERO_BIASES_DEGREES[1],
      targetPositions[1]);
  showPoseStatus("GRIPPER POSE");
}

void commandOpen() {
  // Preserve the current yaw while changing only the jaw-opening coordinate.
  setGripperPoseDegrees(currentCenterDegrees, Config::MAX_JAW_DEGREES);
  Serial.println("Command accepted: OPEN while preserving current yaw");
}

void commandClosed() {
  // Preserve the current yaw while changing only the jaw-opening coordinate.
  setGripperPoseDegrees(currentCenterDegrees, 0.0f);
  Serial.println("Command accepted: CLOSED while preserving current yaw");
}

void handleMotionCommand(char command) {
  if (!motionEnabled) {
    Serial.println("Command rejected: both servo IDs 1 and 5 must be online.");
    return;
  }

  if (commandReceived && command == lastCommand) {
    Serial.println("Command unchanged; no new servo command sent.");
    return;
  }

  if (command == '0') {
    commandOpen();
  } else {
    commandClosed();
  }

  lastCommand = command;
  commandReceived = true;
}

void printCommandHelp() {
  Serial.println();
  Serial.println("Available commands:");
  Serial.println("  0       Open while preserving current yaw");
  Serial.println("  1       Close while preserving current yaw");
  Serial.println("  pose Y J Set yaw centerline and total jaw opening in radians");
  Serial.println("  id N    Permanently change the connected servo ID to N (1-253)");
  Serial.println("  help    Print this command list");
  Serial.println("Use a line ending for 'id N'. Connect ONLY ONE servo when changing IDs.");
  Serial.println("Encoder telemetry streams automatically at 20 Hz when both servos are ready.");
}

bool programServoId(byte newId) {
  if (!idProgrammingEnabled) {
    Serial.println("ID change rejected: connect exactly one physical servo.");
    return false;
  }

  const byte oldId = activeServoId;
  if (newId == oldId) {
    Serial.printf("Servo already uses ID %u; nothing changed.\n", oldId);
    return true;
  }

  // Never overwrite an ID that already responds on the bus.
  if (servos.ping(newId)) {
    Serial.printf("ID change rejected: ID %u is already in use.\n", newId);
    return false;
  }

  motionEnabled = false;
  idProgrammingEnabled = false;
  commandReceived = false;

  char oldIdLine[20];
  char newIdLine[20];
  snprintf(oldIdLine, sizeof(oldIdLine), "Old ID: %u", oldId);
  snprintf(newIdLine, sizeof(newIdLine), "New ID: %u", newId);
  showDisplayStatus("PROGRAMMING ID", oldIdLine, newIdLine);

  Serial.printf("Changing servo ID %u to %u...\n", oldId, newId);
  Serial.println("Do not remove servo power during this operation.");

  // STS3215 configuration is stored in EEPROM: unlock it, write the new ID,
  // then lock it again at the new address. This bounded sequence avoids the
  // unbounded verification loop in STS_Servos 1.2.1 setId().
  if (!servos.writeRegister(oldId, STSRegisters::WRITE_LOCK, 0)) {
    Serial.println("ID change failed: could not unlock the servo EEPROM.");
    showDisplayStatus("ID CHANGE FAILED", "EEPROM unlock error");
    return false;
  }
  delay(5);

  if (!servos.writeRegister(oldId, STSRegisters::ID, newId)) {
    servos.writeRegister(oldId, STSRegisters::WRITE_LOCK, 1);
    Serial.println("ID change failed while writing the new ID.");
    showDisplayStatus("ID CHANGE FAILED", "ID write error");
    return false;
  }
  delay(5);

  bool eepromLocked = false;
  for (uint8_t attempt = 0; attempt < 3 && !eepromLocked; ++attempt) {
    eepromLocked = servos.writeRegister(newId, STSRegisters::WRITE_LOCK, 1);
    if (!eepromLocked) {
      delay(20);
    }
  }

  bool newIdResponds = false;
  for (uint8_t attempt = 0; attempt < 10 && !newIdResponds; ++attempt) {
    delay(50);
    newIdResponds = servos.ping(newId);
  }

  if (!newIdResponds) {
    Serial.println("ID change could not be verified. Power-cycle and scan again.");
    showDisplayStatus("VERIFY FAILED", newIdLine, "Power-cycle board");
    return false;
  }

  // The new address is known even if re-locking EEPROM failed, so retain it
  // for accurate diagnostics. Motion remains disabled unless both steps passed.
  activeServoId = newId;
  if (!eepromLocked) {
    Serial.printf("Servo responds as ID %u, but EEPROM re-lock failed.\n", newId);
    Serial.println("Motion is disabled; power-cycle before further use.");
    showDisplayStatus("ID CHANGED", newIdLine, "LOCK FAILED");
    return false;
  }

  servos.setMode(activeServoId, STSMode::POSITION);
  idProgrammingEnabled = true;
  Serial.printf("Success: servo ID changed from %u to %u.\n", oldId, newId);
  showDisplayStatus("ID CHANGE OK", newIdLine, "Connect both next");
  return true;
}

void processLineCommand(char* command) {
  // Trim spaces at both ends without allocating an Arduino String.
  while (*command == ' ' || *command == '\t') {
    ++command;
  }
  size_t length = strlen(command);
  while (length > 0 &&
         (command[length - 1] == ' ' || command[length - 1] == '\t')) {
    command[--length] = '\0';
  }

  if (length == 0) {
    return;
  }

  if (strcmp(command, "help") == 0) {
    printCommandHelp();
    return;
  }

  if (strncmp(command, "pose ", 5) == 0) {
    if (!motionEnabled) {
      Serial.println("Pose rejected: both servo IDs 1 and 5 must be online.");
      return;
    }

    char* parseEnd = nullptr;
    const float centerRadians = strtof(command + 5, &parseEnd);
    if (parseEnd == command + 5) {
      Serial.println("Invalid pose. Use: pose <center_rad> <opening_rad>");
      return;
    }

    while (*parseEnd == ' ' || *parseEnd == '\t') {
      ++parseEnd;
    }
    char* jawEnd = nullptr;
    const float jawRadians = strtof(parseEnd, &jawEnd);
    if (jawEnd == parseEnd) {
      Serial.println("Invalid pose. Use: pose <center_rad> <opening_rad>");
      return;
    }
    while (*jawEnd == ' ' || *jawEnd == '\t') {
      ++jawEnd;
    }

    if (*jawEnd != '\0' || !isfinite(centerRadians) ||
        !isfinite(jawRadians)) {
      Serial.println("Invalid pose. Both values must be finite radians.");
      return;
    }

    setGripperPoseDegrees(centerRadians * Config::DEGREES_PER_RADIAN,
                          jawRadians * Config::DEGREES_PER_RADIAN);
    commandReceived = false;
    lastCommand = '\0';
    return;
  }

  if (strncmp(command, "id ", 3) == 0 || strncmp(command, "ID ", 3) == 0) {
    char* parseEnd = nullptr;
    const long requestedId = strtol(command + 3, &parseEnd, 10);
    while (*parseEnd == ' ' || *parseEnd == '\t') {
      ++parseEnd;
    }

    if (*parseEnd != '\0' || requestedId < Config::MIN_PROGRAMMABLE_ID ||
        requestedId > Config::MAX_PROGRAMMABLE_ID) {
      Serial.println("Invalid ID. Use: id N, where N is 1 through 253.");
      return;
    }

    programServoId(static_cast<byte>(requestedId));
    return;
  }

  Serial.print("Unknown command: ");
  Serial.println(command);
  printCommandHelp();
}

void handleSerialInput(char incoming) {
  // Preserve the convenient immediate single-byte motion controls. Line
  // endings following a 0 or 1 are harmless and ignored below.
  if (commandLength == 0 && (incoming == '0' || incoming == '1')) {
    handleMotionCommand(incoming);
    return;
  }

  if (incoming == '\r' || incoming == '\n') {
    if (commandLength > 0) {
      commandBuffer[commandLength] = '\0';
      processLineCommand(commandBuffer);
      commandLength = 0;
      commandBuffer[0] = '\0';
    }
    return;
  }

  if (commandLength >= Config::COMMAND_BUFFER_SIZE - 1) {
    Serial.println("Command too long; input discarded.");
    commandLength = 0;
    commandBuffer[0] = '\0';
    return;
  }

  commandBuffer[commandLength++] = incoming;
}

void setup() {
  Serial.begin(Config::MONITOR_BAUD);
  delay(500);

  Serial.println();
  Serial.println("Starting ESP32 dual-servo grasper...");
  Serial.println("The servos hold their poses until both IDs 1 and 5 are ready.");

  Wire.begin(Config::OLED_SDA_PIN, Config::OLED_SCL_PIN);
  displayReady = display.begin(SSD1306_SWITCHCAPVCC, Config::OLED_ADDRESS);
  if (displayReady) {
    showDisplayStatus("Grasper startup", "Scanning servo...");
    Serial.println("Onboard OLED initialized.");
  } else {
    Serial.println("WARNING: onboard OLED was not detected at address 0x3C.");
  }

  Serial1.begin(Config::SERVO_BAUD, SERIAL_8N1,
                Config::SERVO_RX_PIN, Config::SERVO_TX_PIN);
  Serial1.setTimeout(Config::SERVO_READ_TIMEOUT_MS);
  Serial.printf("Servo UART ready: RX=%d, TX=%d, baud=%lu\n",
                Config::SERVO_RX_PIN, Config::SERVO_TX_PIN,
                static_cast<unsigned long>(Config::SERVO_BAUD));

  if (!servos.init(&Serial1)) {
    Serial.println("FAULT: STS servo driver initialization failed.");
    Serial.println("Motion is disabled. Check the UART wiring and interface board.");
    showDisplayStatus("SERVO BUS FAULT", "Driver init failed");
    return;
  }
  Serial.println("STS servo driver initialized.");

  // Broadcast ID 0xFE applies the mode to every servo on the bus. This does
  // not command a target position, so the grasper should not move at startup.
  servos.setMode(0xFE, STSMode::POSITION);
  delay(100);
  Serial.println("Position mode configured using broadcast ID 0xFE.");

  const uint8_t servoCount = scanServoBus();

  if (servoCount == 0) {
    Serial.println("FAULT: no servo responded in the configured scan range.");
    Serial.println("Motion is disabled. Check power, wiring, baud rate, and ID.");
    showDisplayStatus("NO SERVO FOUND", "IDs scanned: 0-20", "Motion disabled");
    return;
  }

  const bool servo1Online = servos.ping(Config::SERVO_IDS[0]);
  const bool servo5Online = servos.ping(Config::SERVO_IDS[1]);

  if (servoCount == 1) {
    idProgrammingEnabled = true;
    Serial.printf("One servo detected at ID %u. ID programming is available.\n",
                  activeServoId);
    Serial.println("Dual-servo motion remains disabled until IDs 1 and 5 are connected.");
    char idLine[20];
    snprintf(idLine, sizeof(idLine), "Servo ID: %u", activeServoId);
    showDisplayStatus(idLine, "ONE SERVO ONLY", "Use: id N");
    printCommandHelp();
    return;
  }

  if (servoCount != Config::SERVO_COUNT || !servo1Online || !servo5Online) {
    Serial.printf("FAULT: found %u servos, but exactly IDs 1 and 5 are required.\n",
                  servoCount);
    Serial.printf("ID 1: %s; ID 5: %s\n",
                  servo1Online ? "ONLINE" : "MISSING",
                  servo5Online ? "ONLINE" : "MISSING");
    Serial.println("Motion and ID programming are disabled.");
    showDisplayStatus("SERVO ID FAULT",
                      servo1Online ? "ID 1: ONLINE" : "ID 1: MISSING",
                      servo5Online ? "ID 5: ONLINE" : "ID 5: MISSING");
    return;
  }

  motionEnabled = true;
  Serial.println("Servo IDs 1 and 5 are ready for synchronized motion.");
  Serial.println("Starting ENCODER timestamp,ID1,ID5 telemetry at 20 Hz.");
  // Establish a deterministic, calibrated startup pose: CLOSED at zero yaw.
  currentCenterDegrees = 0.0f;
  commandClosed();
  printCommandHelp();
}

void loop() {
  // Process every byte already waiting without blocking future loop iterations.
  while (Serial.available() > 0) {
    handleSerialInput(static_cast<char>(Serial.read()));
  }

  streamAbsoluteEncoderPositions();
}
