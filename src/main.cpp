#include <Arduino.h>
#include <HardwareSerial.h>
#include <MS5611.h>
#include <math.h>
// #include <TinyGPSPlus.h>
#include "BluetoothSerial.h"
#include <Adafruit_INA219.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include <DallasTemperature.h>
#include <OneWire.h>
#include <Wire.h>

// Check if Bluetooth is properly enabled
#if !defined(CONFIG_BT_ENABLED) || !defined(CONFIG_BLUEDROID_ENABLED)
#error Bluetooth is not enabled! Please run `make menuconfig` to and enable it
#endif
// ----------------------------------------------------------------------------
// PIN DEFINITIONS (Wemos D1 Mini / ESP8266)
// ----------------------------------------------------------------------------
#define I2C_SDA_PIN 21 // Default ESP32 SDA
#define I2C_SCL_PIN 22 // Default ESP32 SCL

// #define GPS_RX_PIN 16 // D5 (SoftwareSerial RX/UART2)
// #define GPS_TX_PIN 17 // D6 (SoftwareSerial TX/UART2)

#define OAT_PIN 15    // 1-Wire DS18B20 Temp Sensor
#define BUZZER_PIN 25 // Buzzer for variometer audio

// ----------------------------------------------------------------------------
// SENSOR ADDRESSES
// ----------------------------------------------------------------------------
#define MS5611_STATIC_ADDR 0x77 // Default MS5611 address
#define MS5611_TE_ADDR 0x76     // Bring CSB pin to GND on this module
#define MS4525DO_ADDR 0x28      // Common MS4525DO address

// ----------------------------------------------------------------------------
// GLOBAL OBJECTS
// ----------------------------------------------------------------------------
MS5611 staticSensor(MS5611_STATIC_ADDR);
MS5611 teSensor(MS5611_TE_ADDR);

// TinyGPSPlus gps;
// HardwareSerial gpsSerial(2); // ESP32 usually requires HardwareSerial

// Bluetooth Serial object for XCSoar
BluetoothSerial SerialBT;

// New Sensors
Adafruit_MPU6050 mpu;
Adafruit_INA219 ina219;
OneWire oneWire(OAT_PIN);
DallasTemperature oatSensor(&oneWire);

// Audio PWM config
const int freq = 2000;
const int pwmChannel = 0;
const int resolution = 8;
// ----------------------------------------------------------------------------
// KALMAN FILTER FOR VARIOMETER
// ----------------------------------------------------------------------------
class KalmanFilter1D {
private:
  float Q_alt; // Process noise variance for altitude
  float Q_vel; // Process noise variance for velocity
  float R_alt; // Measurement noise variance
  float P_00, P_01, P_10, P_11;
  float x_alt, x_vel;

public:
  KalmanFilter1D(float q_a, float q_v, float r_a) {
    Q_alt = q_a;
    Q_vel = q_v;
    R_alt = r_a;
    P_00 = 1;
    P_01 = 0;
    P_10 = 0;
    P_11 = 1;
    x_alt = 0;
    x_vel = 0;
  }

  void init(float alt) {
    x_alt = alt;
    x_vel = 0.0;
  }

  void update(float z_alt, float dt) {
    // Predict
    x_alt += x_vel * dt;
    P_00 += dt * (dt * P_11 - P_01 - P_10 + Q_alt);
    P_01 -= dt * P_11;
    P_10 -= dt * P_11;
    P_11 += Q_vel * dt;

    // Update
    float S = P_00 + R_alt;
    float K_0 = P_00 / S;
    float K_1 = P_10 / S;
    float y = z_alt - x_alt;

    x_alt += K_0 * y;
    x_vel += K_1 * y;

    float P00_temp = P_00;
    float P01_temp = P_01;
    P_00 -= K_0 * P00_temp;
    P_01 -= K_0 * P01_temp;
    P_10 -= K_1 * P00_temp;
    P_11 -= K_1 * P01_temp;
  }

  float getAltitude() { return x_alt; }
  float getVelocity() { return x_vel; }
};

// ----------------------------------------------------------------------------
// VARIABLES
// ----------------------------------------------------------------------------
unsigned long lastUpdate = 0;
const int UPDATE_RATE_MS = 100; // 10Hz updates for XCSoar

float staticPressurePa = 101325.0; // Current static pressure in Pa
float dynamicPressurePa = 0.0;     // Current pitot dynamic pressure in Pa
float tePressurePa = 101325.0;     // Current total energy pressure in Pa

// Kalman filter for TE altitude: Q_alt, Q_vel, R_alt
KalmanFilter1D teKalman(0.01, 0.05, 0.1);
bool kalmanInitialized = false;

float teVario = 0.0; // Total energy variometer value (m/s)

// NMEA Checksum Calculator
String addNmeaChecksum(String sentence) {
  int checksum = 0;
  for (int i = 0; i < sentence.length(); i++) {
    checksum ^= sentence.charAt(i);
  }

  String hexStr = String(checksum, HEX);
  hexStr.toUpperCase();
  if (hexStr.length() < 2)
    hexStr = "0" + hexStr;

  return "$" + sentence + "*" + hexStr;
}

// ----------------------------------------------------------------------------
// SENSOR READING FUNCTIONS
// ----------------------------------------------------------------------------

void initSensors() {
  Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN);

  if (!staticSensor.begin()) {
    Serial.println("Static MS5611 (0x77) not found!");
  }
  if (!teSensor.begin()) {
    Serial.println("TE MS5611 (0x76) not found!");
  }

  // Init MPU6050 (IMU)
  if (!mpu.begin()) {
    Serial.println("Failed to find MPU6050 chip");
  } else {
    mpu.setAccelerometerRange(MPU6050_RANGE_8_G);
    mpu.setGyroRange(MPU6050_RANGE_500_DEG);
    mpu.setFilterBandwidth(MPU6050_BAND_21_HZ);
  }

  // Init INA219 (Voltage/Current)
  if (!ina219.begin()) {
    Serial.println("Failed to find INA219 chip");
  }

  // Init OAT Sensor
  oatSensor.begin();

  // Setup Buzzer PWM
  ledcSetup(pwmChannel, freq, resolution);
  ledcAttachPin(BUZZER_PIN, pwmChannel);
}

void readMS4525DO() {
  uint8_t dp_status = 0;
  uint16_t dp_raw = 0;

  Wire.requestFrom(MS4525DO_ADDR, 2);
  if (Wire.available() >= 2) {
    uint8_t byte1 = Wire.read();
    uint8_t byte2 = Wire.read();

    dp_status = (byte1 & 0xC0) >> 6;
    dp_raw = ((byte1 & 0x3F) << 8) | byte2;

    if (dp_status == 0) { // Valid data
      // Transfer function for 1 PSI, assuming Type A (10% to 90% of 16383)
      // Range: -1 to +1 PSI (differential)
      float p_psi = ((float)(dp_raw - 1638) * 2.0 / (14745.0 - 1638.0)) - 1.0;
      dynamicPressurePa = p_psi * 6894.76;
    }
  }
}

void readPressures() {
  // Read Static
  staticSensor.read();
  staticPressurePa = staticSensor.getPressure() * 100.0; // hPa to Pa

  // Read TE
  teSensor.read();
  tePressurePa = teSensor.getPressure() * 100.0;

  // Simple Altitude calculation from TE pressure for the variometer calculation
  // (We use standard atmosphere equation just for the rate of change
  // calculation)
  float teAltitude = 44330.0 * (1.0 - pow(tePressurePa / 101325.0, 0.1903));

  float dt = (millis() - lastUpdate) / 1000.0;
  if (dt > 0.0) {
    if (!kalmanInitialized) {
      teKalman.init(teAltitude);
      kalmanInitialized = true;
    } else {
      teKalman.update(teAltitude, dt);
    }
    teVario = teKalman.getVelocity();
  }

  // Read Pitot
  readMS4525DO();

  // Read OAT
  oatSensor.requestTemperatures();
  float oatTemp = oatSensor.getTempCByIndex(0);

  // Read Battery
  float busvoltage = ina219.getBusVoltage_V();
  float current_mA = ina219.getCurrent_mA();

  // Read IMU (Pitch/Roll are normally calculated from accel/gyro here)
  sensors_event_t a, g, temp;
  mpu.getEvent(&a, &g, &temp);

  // Audio Vario Feedback
  if (teVario > 0.5) {
    // Lift: Beep higher pitch based on climb rate
    ledcWriteTone(pwmChannel, 1000 + (teVario * 200));
  } else if (teVario < -2.0) {
    // Sink: Low tone
    ledcWriteTone(pwmChannel, 300);
  } else {
    // Zero / neutral: silenced
    ledcWriteTone(pwmChannel, 0);
  }

  /*
  // --------------------------------------------------------------------------
  // MOCK DATA FOR TESTING WITHOUT SENSORS (Uncomment to use)
  // --------------------------------------------------------------------------
  // We will overwrite the real sensor readings with a sine wave that changes
  over time.
  // This will make the variometer needle in XCSoar bounce up and down!
  float timeSecs = millis() / 1000.0;

  // Oscillate static pressure between roughly 90000 Pa and 100000 Pa (approx
  1000m to 100m altitude) staticPressurePa = 95000.0 + (sin(timeSecs * 0.5) *
  5000.0);

  // Oscillate TE Vario between -3.0 m/s and +3.0 m/s
  teVario = sin(timeSecs * 0.8) * 3.0;

  // Oscillate airspeed (dynamic pressure) between 0 and 500 Pa (approx 0 to 100
  km/h) dynamicPressurePa = 250.0 + (sin(timeSecs * 1.0) * 250.0);
  */
}

void setup() {
  Serial.begin(115200);
  Serial.println("Glider Sensor Starting...");

  // Initialize Bluetooth
  SerialBT.begin("GliderSensor_BT"); // Bluetooth device name seen by XCSoar
  Serial.println("Bluetooth started. Ready to pair as 'GliderSensor_BT'.");

  // Initialize GPS Serial
  // gpsSerial.begin(9600, SERIAL_8N1, GPS_RX_PIN, GPS_TX_PIN);

  // Init I2C and sensors
  initSensors();

  lastUpdate = millis();
}

void loop() {
  unsigned long now = millis();

  /*
  // 1. Process incoming GPS NMEA sentences
  while (gpsSerial.available() > 0) {
    char c = gpsSerial.read();
    gps.encode(c);

    // Pass raw GPS NMEA down the Bluetooth pipe as well,
    // so XCSoar can use it directly for location.
    SerialBT.write(c);
    Serial.write(c); // For debugging
  }
  */

  // 2. Perform periodic sensor updates and transmit OpenVario sentences
  if (now - lastUpdate >= UPDATE_RATE_MS) {
    readPressures();

    // Construct OpenVario $POV,P sentence (Pressures in Pascal)
    // Format: $POV,P,static_pa,dynamic_pa
    char pov_p[64];
    snprintf(pov_p, sizeof(pov_p), "POV,P,%.2f,%.2f", staticPressurePa,
             dynamicPressurePa);
    String pov_p_nmea = addNmeaChecksum(pov_p);

    // Construct OpenVario $POV,E sentence (TE variometer)
    // Format: $POV,E,te_vario,mac_cready,wind_dir,wind_spd
    char pov_e[64];
    snprintf(pov_e, sizeof(pov_e), "POV,E,%.2f,0.00,,", teVario);
    String pov_e_nmea = addNmeaChecksum(pov_e);

    // Send NMEA over standard Serial for debugging and/or wired XCSoar
    // connection
    Serial.println(pov_p_nmea);
    Serial.println(pov_e_nmea);

    // Send NMEA over Bluetooth for XCSoar!
    SerialBT.println(pov_p_nmea);
    SerialBT.println(pov_e_nmea);

    lastUpdate = now;
  }
}
