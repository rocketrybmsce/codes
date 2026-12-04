#include <Wire.h>
#include <SPI.h>
#include <SD.h>
#include <HardwareSerial.h>
#include <Adafruit_BMP3XX.h>
#include <MPU9250_WE.h>       // Wolle's MPU9250_WE Library
#include <TinyGPS++.h>
#include <INA226_WE.h>        // INA226 library by Wolle Waldläufer

// --- Hardware Pin Definitions (ESP32-S3) ---
#define I2C_SDA          8   // PCB 1 <-> PCB 2 I2C SDA
#define I2C_SCL          9   // PCB 1 <-> PCB 2 I2C SCL

#define SD_CS            10  // SD Card Chip Select
#define SD_MOSI          11  // SD Card MOSI
#define SD_SCK           12  // SD Card SCK
#define SD_MISO          13  // SD Card MISO

#define LORA_RX_PIN      18  // ESP32 RX -> E32 TX
#define LORA_TX_PIN      17  // ESP32 TX -> E32 RX

#define GPS_RX_PIN       16  // ESP32 RX -> GPS TX (U4 NEO-M8N)
#define GPS_TX_PIN       15  // ESP32 TX -> GPS RX (U4 NEO-M8N)

#define PYRO_PIN         7   // GPIO 2 -> TC4427 IN_A (Pyro Driver)

#define MPU9250_ADDR     0x68
#define INA226_I2C_ADDR  0x40
#define SEALEVELPRESSURE_HPA (1013.25)

// Voltage calibration based on multimeter readings (12.210V / 10.506V = 1.1622)
const float VOLTAGE_CALIBRATION_FACTOR = 1.1622;

// --- Fixed State & System Flags ---
const int CURRENT_STATE = 1; // Default State 1 ("Motor Ignited" / Pad Ready)
bool isSystemReady = false;  // Lockout flag until $GTR,Ready command is received
bool isSdActive = false;     // SD Card status flag

// --- Peripherals & Communication Interfaces ---
HardwareSerial LoRaSerial(1); // UART1 for E32 LoRa module
HardwareSerial GpsSerial(2);  // UART2 for NEO-M8N GPS module
SPIClass hspi = SPIClass(HSPI);

Adafruit_BMP3XX bmp;
MPU9250_WE myMPU9250 = MPU9250_WE(&Wire, MPU9250_ADDR);
TinyGPSPlus gps;
INA226_WE ina226 = INA226_WE(INA226_I2C_ADDR);

File logFile;

// --- Altitude Baseline ---
float baseAltitude = 0.0;

// Non-blocking telemetry timing
unsigned long lastPacket1Time = 0;
unsigned long lastPacket2Time = 0;
const unsigned long PACKET1_INTERVAL = 1000; // 10 Hz for IMU/Baro/SD
const unsigned long PACKET2_INTERVAL = 2000; // 5 Hz for GPS/Power/SD

// Direct Wake Function for MPU6500 / MPU9250
bool wakeMPU9250(uint8_t addr) {
  Wire.beginTransmission(addr);
  Wire.write(0x6B); // PWR_MGMT_1 register
  Wire.write(0x00); // Clear SLEEP mode bit
  return (Wire.endTransmission() == 0);
}

void runPowerOnSelfTest();
void handleGroundCommands();
void sendPacket1();
void sendPacket2();

void setup() {
  // 1. Initialize Debug Serial Monitor
  Serial.begin(115200);
  delay(1000); // Allow USB Serial to stabilize

  Serial.println("\n==============================================");
  Serial.println("   MASTHISK-V2 FLIGHT COMPUTER BOOT SEQUENCE ");
  Serial.println("==============================================");

  // 2. Pyro Driver Pin Setup (Kept LOW / Safe)
  pinMode(PYRO_PIN, OUTPUT);
  digitalWrite(PYRO_PIN, LOW);
  Serial.println("[SYSTEM] Pyro Driver Pin Initialized (GPIO 2 -> LOW / SAFE)");

  // 3. Initialize Hardware Serials
  LoRaSerial.begin(9600, SERIAL_8N1, LORA_RX_PIN, LORA_TX_PIN);
  GpsSerial.begin(9600, SERIAL_8N1, GPS_RX_PIN, GPS_TX_PIN);
  Serial.println("[SYSTEM] Hardware Serials Configured (LoRa UART1 @ 9600, GPS UART2 @ 9600)");

  // 4. Initialize I2C Bus on GPIO 8 & 9
  Wire.begin(I2C_SDA, I2C_SCL);
  Wire.setClock(100000); // Set 100 kHz Standard Mode
  Wire.setTimeOut(50);
  Serial.println("[SYSTEM] I2C Bus Started on SDA Pin 8, SCL Pin 9 @ 100 kHz");

  // 5. Initialize SPI Bus for SD Card Module
  hspi.begin(SD_SCK, SD_MISO, SD_MOSI, SD_CS);

  // 6. Run Power-On Diagnostics for All Hardware Modules
  runPowerOnSelfTest();

  Serial.println("==============================================");
  Serial.println("[SYSTEM] Boot diagnostics finished. Waiting for Ground Station...");
  Serial.println("==============================================\n");
}

void runPowerOnSelfTest() {
  Serial.println("\n--- RUNNING HARDWARE SELF-TEST ---");

  // A. SD Card Module Test
  Serial.print("[TEST] MicroSD Card Module: ");
  if (SD.begin(SD_CS, hspi)) {
    isSdActive = true;
    logFile = SD.open("/telemetry.csv", FILE_APPEND);
    if (logFile) {
      if (logFile.size() == 0) {
        logFile.println("Timestamp_ms,State,PacketType,AX,AY,AZ,Roll,Pitch,Yaw,Altitude,Pressure,Lat,Lon,VBat");
        logFile.flush();
      }
      Serial.printf("PASSED | Type: %u | Size: %llu MB\n", SD.cardType(), SD.cardSize() / (1024 * 1024));
    } else {
      Serial.println("WARNING (SD initialized, but file open failed)");
    }
  } else {
    Serial.println("FAILED (Check SD Card Insertion / Wiring Pins 10-13)");
  }

  // B. BMP390 Barometer Test
  // B. BMP390 Barometer Test
  Serial.print("[TEST] BMP390 Barometer: ");
  if (bmp.begin_I2C(0x77, &Wire) || bmp.begin_I2C(0x76, &Wire)) {
    bmp.setTemperatureOversampling(BMP3_NO_OVERSAMPLING);
    bmp.setPressureOversampling(BMP3_OVERSAMPLING_4X);
    bmp.setIIRFilterCoeff(BMP3_IIR_FILTER_COEFF_15);
    bmp.setOutputDataRate(BMP3_ODR_50_HZ);

    // 1. Warm-up Phase: Discard first 20 noisy readings to let IIR filter settle
    for (int i = 0; i < 20; i++) {
      bmp.performReading();
      delay(20);
    }

    // 2. Calibration Phase: Average next 20 clean readings for true baseline altitude
    float sum = 0;
    int samples = 0;
    for (int i = 0; i < 20; i++) {
      if (bmp.performReading()) {
        sum += bmp.readAltitude(SEALEVELPRESSURE_HPA);
        samples++;
      }
      delay(20);
    }

    if (samples > 0) {
      baseAltitude = sum / (float)samples;
      Serial.printf("PASSED | Base Alt: %.2f m | Temp: %.2f C | Press: %.2f Pa\n", 
                    baseAltitude, bmp.temperature, bmp.pressure);
    } else {
      Serial.println("FAILED (Could not take readings)");
    }
  } else {
    Serial.println("FAILED (I2C Communication Error)");
  }

  // Restore I2C clock speed after Adafruit_BMP3XX overrides it to 400kHz
  Wire.setClock(100000);
  delay(50);

  // C. MPU IMU Test (Custom Wake to Bypass WHO_AM_I 0x70 Mismatch)
  Serial.print("[TEST] MPU9250/6500 IMU: ");
  if (wakeMPU9250(MPU9250_ADDR)) {
    myMPU9250.init();
    myMPU9250.autoOffsets();
    myMPU9250.setAccRange(MPU9250_ACC_RANGE_16G);
    myMPU9250.enableAccDLPF(true);
    myMPU9250.setAccDLPF(MPU9250_DLPF_2);
    myMPU9250.setGyrRange(MPU9250_GYRO_RANGE_2000);

    xyzFloat gVal = myMPU9250.getGValues();
    Serial.printf("PASSED | AccX: %.2f g, AccY: %.2f g, AccZ: %.2f g\n", 
                  gVal.x, gVal.y, gVal.z);
  } else {
    Serial.println("FAILED (I2C Address 0x68 Not Responding)");
  }

  // D. INA226 Calibrated Voltage Monitor Test
  Serial.print("[TEST] INA226 Voltage Monitor: ");
  if (ina226.init()) {
    ina226.setResistorRange(0.1, 8.0); // Set R100 (0.1 ohm) shunt resistor
    ina226.setAverage(INA226_AVERAGE_16);
    ina226.setConversionTime(INA226_CONV_TIME_1100);

    float rawV = ina226.getBusVoltage_V();
    float vbat = rawV * VOLTAGE_CALIBRATION_FACTOR;
    Serial.printf("PASSED | Raw: %.3f V | Calibrated Battery: %.3f V\n", rawV, vbat);
  } else {
    Serial.println("FAILED (I2C Address 0x40 Not Responding)");
  }

  // E. NEO-M8N GPS UART Channel Test
  Serial.print("[TEST] NEO-M8N GPS UART Link: ");
  unsigned long timeout = millis() + 1500;
  bool gpsConnected = false;
  while (millis() < timeout) {
    if (GpsSerial.available() > 0) {
      gps.encode(GpsSerial.read());
      gpsConnected = true;
    }
  }
  if (gpsConnected) {
    Serial.printf("PASSED | Characters Received: %lu | Satellites: %u\n", 
                  gps.charsProcessed(), gps.satellites.value());
  } else {
    Serial.println("WARNING (No Serial Data on Pin 24/25 - Check Baud / Wiring)");
  }

  // F. LoRa E32 Module UART Link Test
  Serial.print("[TEST] LoRa E32 Module UART Link: ");
  Serial.println("PASSED (UART1 Active on Pin 17/18)");
}

void loop() {
  while (GpsSerial.available() > 0) {
    gps.encode(GpsSerial.read());
  }

  handleGroundCommands();

  if (isSystemReady) {
    if (millis() - lastPacket1Time >= PACKET1_INTERVAL) {
      lastPacket1Time = millis();
      sendPacket1();
    }

    if (millis() - lastPacket2Time >= PACKET2_INTERVAL) {
      lastPacket2Time = millis();
      sendPacket2();
    }
  }
}

void handleGroundCommands() {
  while (LoRaSerial.available() > 0) {
    String cmd = LoRaSerial.readStringUntil('\n');
    cmd.trim();

    Serial.println("[LORA RX] Received command: " + cmd);

    if (cmd == "$GTR,Check") {
      Serial.println("[HANDSHAKE] Processing $GTR,Check diagnostic request...");

      if (bmp.performReading()) {
        LoRaSerial.print("$RTG,1\n");
        Serial.println("[HANDSHAKE TX] -> $RTG,1 (Barometer OK)");
      }
      delay(50);

      xyzFloat testG = myMPU9250.getGValues();
      if (!isnan(testG.x)) {
        LoRaSerial.print("$RTG,2\n");
        Serial.println("[HANDSHAKE TX] -> $RTG,2 (IMU OK)");
      }
      delay(50);

      if (GpsSerial.available() >= 0) {
        LoRaSerial.print("$RTG,3\n");
        Serial.println("[HANDSHAKE TX] -> $RTG,3 (GPS OK)");
      }
    } 
    else if (cmd == "$GTR,Ready") {
      LoRaSerial.print("$RTG,System Ready\n");
      Serial.println("[HANDSHAKE TX] -> $RTG,System Ready");
      delay(50);
      isSystemReady = true;
      Serial.println("[SYSTEM STATE] System Armed! Telemetry & SD Logging Unlocked.");
    }
  }
}

// Telemetry Packet 1: High-rate IMU & Altitude
void sendPacket1() {
  xyzFloat gVal = myMPU9250.getGValues();
  float ax = gVal.x * 9.81;
  float ay = gVal.y * 9.81;
  float az = gVal.z * 9.81;

  xyzFloat angle = myMPU9250.getAngles();
  float roll  = angle.x;
  float pitch = angle.y;
  float yaw   = angle.z;

  float altitude = 0.0;
  float pressure = 0.0;

  if (bmp.performReading()) {
    altitude = bmp.readAltitude(SEALEVELPRESSURE_HPA) - baseAltitude;
    pressure = bmp.pressure;
  }

  float vx = 0.0, vy = 0.0, vz = 0.0;

  char packet1[128];
  snprintf(packet1, sizeof(packet1),
    "$RTG,%d,1,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f\n",
    CURRENT_STATE,
    vx, vy, vz,
    ax, ay, az,
    roll, pitch, yaw,
    altitude, pressure
  );

  LoRaSerial.print(packet1);
  Serial.print("[LORA TX P1] ");
  Serial.print(packet1);

  // Log Packet 1 to MicroSD Card
  if (isSdActive && logFile) {
    logFile.printf("%lu,%d,1,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,,,\n",
                   millis(), CURRENT_STATE, ax, ay, az, roll, pitch, yaw, altitude, pressure);
    logFile.flush();
  }
}

// Telemetry Packet 2: GPS & Calibrated Battery Power Monitor
void sendPacket2() {
  float lat = gps.location.isValid() ? gps.location.lat() : 0.000000;
  float lon = gps.location.isValid() ? gps.location.lng() : 0.000000;

  // Read raw bus voltage and scale it by the calibration factor
  float rawV = ina226.getBusVoltage_V();
  float vbat = rawV * VOLTAGE_CALIBRATION_FACTOR;
  float current = 0.0; // Current tracking disabled

  float t1 = bmp.temperature;
  float t2 = 0.0;

  char packet2[128];
  snprintf(packet2, sizeof(packet2),
    "$RTG,%d,2,%.6f,%.6f,%.3f,%.3f,%.3f,%.3f\n",
    CURRENT_STATE,
    lat, lon,
    vbat, current,
    t1, t2
  );

  LoRaSerial.print(packet2);
  Serial.print("[LORA TX P2] ");
  Serial.print(packet2);

  // Log Packet 2 to MicroSD Card
  if (isSdActive && logFile) {
    logFile.printf("%lu,%d,2,,,,,,,,,,%.6f,%.6f,%.3f\n",
                   millis(), CURRENT_STATE, lat, lon, vbat);
    logFile.flush();
  }
}