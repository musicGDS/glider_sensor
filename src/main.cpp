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
// PIN DEFINITIONS (ESP32)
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
// 3-STATE KALMAN FILTER FOR VARIOMETER (Fuses IMU Z-Axis + Altimeter)
// ----------------------------------------------------------------------------
class KalmanVario {
private:
  float x_alt, x_vel,
      x_bias;    // states: altitude, velocity, accel bias (gravity)
  float P[3][3]; // covariance matrix
  float Q_alt, Q_vel, Q_bias; // process noise variances
  float R_alt;                // measurement noise variance

public:
  KalmanVario(float q_a, float q_v, float q_b, float r_a) {
    Q_alt = q_a;
    Q_vel = q_v;
    Q_bias = q_b;
    R_alt = r_a;

    x_alt = 0;
    x_vel = 0;
    x_bias = 9.81; // Initial bias assumes 1g pointing down (MPU Z-axis)

    for (int i = 0; i < 3; i++) {
      for (int j = 0; j < 3; j++) {
        P[i][j] = (i == j) ? 1.0 : 0.0;
      }
    }
  }

  void init(float alt) {
    x_alt = alt;
    x_vel = 0.0;
    x_bias = 9.81;
  }

  // z_alt = pressure altitude (m)
  // a_meas = z-axis acceleration (m/s^2)
  void update(float z_alt, float a_meas, float dt) {
    float dt2 = dt * dt;

    // 1. Predict
    float a_net = a_meas - x_bias;
    x_alt = x_alt + x_vel * dt + 0.5 * a_net * dt2;
    x_vel = x_vel + a_net * dt;
    // x_bias = x_bias (constant bias model)

    // Covariance Predict (P = F * P * F^T + Q)
    float P00 = P[0][0], P01 = P[0][1], P02 = P[0][2];
    float P10 = P[1][0], P11 = P[1][1], P12 = P[1][2];
    float P20 = P[2][0], P21 = P[2][1], P22 = P[2][2];

    P[0][0] = P00 + P10 * dt - 0.5 * P20 * dt2 +
              (P01 + P11 * dt - 0.5 * P21 * dt2) * dt -
              0.5 * (P02 + P12 * dt - 0.5 * P22 * dt2) * dt2 + Q_alt;
    P[0][1] = P01 + P11 * dt - 0.5 * P21 * dt2 +
              (P02 + P12 * dt - 0.5 * P22 * dt2) * dt;
    P[0][2] = P02 + P12 * dt - 0.5 * P22 * dt2;

    P[1][0] =
        P10 - P20 * dt + (P11 - P21 * dt) * dt - 0.5 * (P12 - P22 * dt) * dt2;
    P[1][1] = P11 - P21 * dt + (P12 - P22 * dt) * dt + Q_vel;
    P[1][2] = P12 - P22 * dt;

    P[2][0] = P20 + P21 * dt - 0.5 * P22 * dt2;
    P[2][1] = P21 + P22 * dt;
    P[2][2] = P22 + Q_bias;

    // 2. Update
    float y = z_alt - x_alt;   // Innovation
    float S = P[0][0] + R_alt; // Innovation covariance

    float K0 = P[0][0] / S; // Kalman gain
    float K1 = P[1][0] / S;
    float K2 = P[2][0] / S;

    x_alt = x_alt + K0 * y;
    x_vel = x_vel + K1 * y;
    x_bias = x_bias + K2 * y;

    // Covariance Update (P = (I - K * H) * P)
    P00 = P[0][0];
    P01 = P[0][1];
    P02 = P[0][2];
    P10 = P[1][0];
    P11 = P[1][1];
    P12 = P[1][2];
    P20 = P[2][0];
    P21 = P[2][1];
    P22 = P[2][2];

    P[0][0] = (1 - K0) * P00;
    P[0][1] = (1 - K0) * P01;
    P[0][2] = (1 - K0) * P02;

    P[1][0] = -K1 * P00 + P10;
    P[1][1] = -K1 * P01 + P11;
    P[1][2] = -K1 * P02 + P12;

    P[2][0] = -K2 * P00 + P20;
    P[2][1] = -K2 * P01 + P21;
    P[2][2] = -K2 * P02 + P22;
  }

  float getAltitude() { return x_alt; }
  float getVelocity() { return x_vel; }
  float getBias() { return x_bias; }
};

// ----------------------------------------------------------------------------
// VARIABLES
// ----------------------------------------------------------------------------
unsigned long lastUpdate = 0;
const int UPDATE_RATE_MS = 100; // 10Hz updates for XCSoar

float staticPressurePa = 101325.0; // Current static pressure in Pa
float dynamicPressurePa = 0.0;     // Current pitot dynamic pressure in Pa
float tePressurePa = 101325.0;     // Current total energy pressure in Pa

// Kalman filter incorporating Alt, Vario, and Bias: Q_alt, Q_vel, Q_bias, R_alt
KalmanVario teKalman(0.001, 0.01, 0.005, 0.5);
bool kalmanInitialized = false;

float teVario = 0.0;  // Total energy variometer value (m/s)
float oatTempC = 0.0; // Outside Air Temperature in Celsius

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

  // Setup Buzzer PWM (ESP32 Core 2.x API)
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

  // Read IMU (Pitch/Roll are normally calculated from accel/gyro here)
  sensors_event_t a, g, temp;
  mpu.getEvent(&a, &g, &temp);

  // We use Z-axis acceleration to aid the variometer.
  // We flip the sign depending on device orientation so that UP is positive.
  // Assuming the MPU is mounted flat with Z marking pointing UP.
  float z_accel = a.acceleration.z;

  float dt = (millis() - lastUpdate) / 1000.0;
  if (dt > 0.0) {
    if (!kalmanInitialized) {
      teKalman.init(teAltitude);
      kalmanInitialized = true;
    } else {
      // Feed pressure altitude, Z-axis acceleration, and dt into Kalman filter
      teKalman.update(teAltitude, z_accel, dt);
    }
    teVario = teKalman.getVelocity();
  }

  // Read Pitot
  readMS4525DO();

  // Read OAT
  oatSensor.requestTemperatures();
  oatTempC = oatSensor.getTempCByIndex(0);

  // Read Battery
  float busvoltage = ina219.getBusVoltage_V();
  float current_mA = ina219.getCurrent_mA();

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

  // --------------------------------------------------------------------------
  // MOCK DATA FOR TESTING WITHOUT SENSORS (Uncomment to use)
  // --------------------------------------------------------------------------
  // We will overwrite the real sensor readings with a sine wave that changes
  // over time. This will make the variometer needle in XCSoar bounce up and
  // down!
  float timeSecs = millis() / 1000.0;

  // Oscillate static pressure between roughly 90000 Pa and 100000 Pa (approx
  // 1000m to 100m altitude)
  staticPressurePa = 95000.0 + (sin(timeSecs * 0.5) * 5000.0);

  // Oscillate TE Vario between -3.0 m/s and +3.0 m/s
  teVario = sin(timeSecs * 0.8) * 3.0;

  // Oscillate airspeed (dynamic pressure) between 0 and 500 Pa (approx 0 to 100
  // km/h)
  dynamicPressurePa = 250.0 + (sin(timeSecs * 1.0) * 250.0);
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

    // Construct OpenVario $POV,P sentence (Static pressure in hPa)
    // Format: $POV,P,static_hpa
    char pov_p[64];
    snprintf(pov_p, sizeof(pov_p), "POV,P,%.2f", staticPressurePa / 100.0f);
    String pov_p_nmea = addNmeaChecksum(pov_p);

    // Construct OpenVario $POV,Q sentence (Dynamic pressure in Pa)
    // Format: $POV,Q,dynamic_pa
    char pov_q[64];
    snprintf(pov_q, sizeof(pov_q), "POV,Q,%.2f", dynamicPressurePa);
    String pov_q_nmea = addNmeaChecksum(pov_q);

    // Construct OpenVario $POV,E sentence (TE variometer)
    // Format: $POV,E,te_vario,mac_cready,wind_dir,wind_spd
    char pov_e[64];
    snprintf(pov_e, sizeof(pov_e), "POV,E,%.2f,0.00,,", teVario);
    String pov_e_nmea = addNmeaChecksum(pov_e);

    // Construct OpenVario $POV,T sentence (Temperature)
    // Format: $POV,T,temp_c
    char pov_t[64];
    snprintf(pov_t, sizeof(pov_t), "POV,T,%.2f", oatTempC);
    String pov_t_nmea = addNmeaChecksum(pov_t);

    // Send NMEA over standard Serial for debugging and/or wired XCSoar
    // connection
    Serial.println(pov_p_nmea);
    Serial.println(pov_q_nmea);
    Serial.println(pov_e_nmea);
    Serial.println(pov_t_nmea);

    // Send NMEA over Bluetooth for XCSoar!
    SerialBT.println(pov_p_nmea);
    SerialBT.println(pov_q_nmea);
    SerialBT.println(pov_e_nmea);
    SerialBT.println(pov_t_nmea);

    lastUpdate = now;
  }
}
