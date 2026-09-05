#include <Arduino.h>
#include <HardwareSerial.h>
#include <MS5611.h>
#include <math.h>
#include "BluetoothSerial.h"
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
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

// ----------------------------------------------------------------------------
// SENSOR ADDRESSES
// ----------------------------------------------------------------------------
#define MS5611_STATIC_ADDR 0x77 // Default MS5611 address

// ----------------------------------------------------------------------------
// GLOBAL OBJECTS
// ----------------------------------------------------------------------------
MS5611 staticSensor(MS5611_STATIC_ADDR);
BluetoothSerial SerialBT;
Adafruit_MPU6050 mpu;

// ----------------------------------------------------------------------------
// 3-STATE KALMAN FILTER FOR VARIOMETER (Fuses IMU Z-Axis + Altimeter)
// ----------------------------------------------------------------------------
class KalmanVario {
private:
  float x_alt, x_vel, x_bias; // states: altitude, velocity, accel bias (gravity)
  float P[3][3];              // covariance matrix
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
    x_bias = 9.81;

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

  void update(float z_alt, float a_meas, float dt) {
    float dt2 = dt * dt;
    
    // 1. Predict
    float a_net = a_meas - x_bias;
    x_alt = x_alt + x_vel * dt + 0.5 * a_net * dt2;
    x_vel = x_vel + a_net * dt;

    float P00 = P[0][0], P01 = P[0][1], P02 = P[0][2];
    float P10 = P[1][0], P11 = P[1][1], P12 = P[1][2];
    float P20 = P[2][0], P21 = P[2][1], P22 = P[2][2];

    P[0][0] = P00 + P10*dt - 0.5*P20*dt2 + (P01 + P11*dt - 0.5*P21*dt2)*dt - 0.5*(P02 + P12*dt - 0.5*P22*dt2)*dt2 + Q_alt;
    P[0][1] = P01 + P11*dt - 0.5*P21*dt2 - (P02 + P12*dt - 0.5*P22*dt2)*dt;
    P[0][2] = P02 + P12*dt - 0.5*P22*dt2;

    P[1][0] = P10 - P20*dt + (P11 - P21*dt)*dt - 0.5*(P12 - P22*dt)*dt2;
    P[1][1] = P11 - P21*dt - (P12 - P22*dt)*dt + Q_vel;
    P[1][2] = P12 - P22*dt;

    P[2][0] = P20 + P21*dt - 0.5*P22*dt2;
    P[2][1] = P21 - P22*dt;
    P[2][2] = P22 + Q_bias;

    // 2. Update
    float y = z_alt - x_alt; 
    float S = P[0][0] + R_alt; 
    
    float K0 = P[0][0] / S; 
    float K1 = P[1][0] / S;
    float K2 = P[2][0] / S;

    x_alt = x_alt + K0 * y;
    x_vel = x_vel + K1 * y;
    x_bias = x_bias + K2 * y;

    P00 = P[0][0]; P01 = P[0][1]; P02 = P[0][2];
    P10 = P[1][0]; P11 = P[1][1]; P12 = P[1][2];
    P20 = P[2][0]; P21 = P[2][1]; P22 = P[2][2];

    P[0][0] = (1 - K0)*P00;
    P[0][1] = (1 - K0)*P01;
    P[0][2] = (1 - K0)*P02;

    P[1][0] = -K1*P00 + P10;
    P[1][1] = -K1*P01 + P11;
    P[1][2] = -K1*P02 + P12;

    P[2][0] = -K2*P00 + P20;
    P[2][1] = -K2*P01 + P21;
    P[2][2] = -K2*P02 + P22;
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

// Kalman filter incorporating Alt, Vario, and Bias: Q_alt, Q_vel, Q_bias, R_alt
KalmanVario teKalman(0.001, 0.01, 0.005, 0.5);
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

  // Init MPU6050 (IMU)
  if (!mpu.begin()) {
    Serial.println("Failed to find MPU6050 chip");
  } else {
    mpu.setAccelerometerRange(MPU6050_RANGE_8_G);
    mpu.setGyroRange(MPU6050_RANGE_500_DEG);
    mpu.setFilterBandwidth(MPU6050_BAND_21_HZ);
  }
}

void readPressures() {
  // Read Static
  staticSensor.read();
  staticPressurePa = staticSensor.getPressure() * 100.0; // hPa to Pa

  // Simple Altitude calculation from pressure
  float teAltitude = 44330.0 * (1.0 - pow(staticPressurePa / 101325.0, 0.1903));

  // Read IMU (Pitch/Roll are normally calculated from accel/gyro here)
  sensors_event_t a, g, temp;
  mpu.getEvent(&a, &g, &temp);

  // We use Z-axis acceleration to aid the variometer.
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

  // --------------------------------------------------------------------------
  // MOCK DATA FOR TESTING WITHOUT SENSORS (Uncomment to use)
  // --------------------------------------------------------------------------
  /*
  float timeSecs = millis() / 1000.0;
  staticPressurePa = 95000.0 + (sin(timeSecs * 0.5) * 5000.0);
  teVario = sin(timeSecs * 0.8) * 3.0;
  */
}

void setup() {
  Serial.begin(115200);
  Serial.println("Glider Sensor MINIMAL Starting...");

  // Initialize Bluetooth
  SerialBT.begin("GliderSensor_MIN"); // Bluetooth device name seen by XCSoar
  Serial.println("Bluetooth started. Ready to pair as 'GliderSensor_MIN'.");

  // Init I2C and sensors
  initSensors();

  lastUpdate = millis();
}

void loop() {
  unsigned long now = millis();

  // 2. Perform periodic sensor updates and transmit OpenVario sentences
  if (now - lastUpdate >= UPDATE_RATE_MS) {
    readPressures();

    // Construct OpenVario $POV,P sentence (Static pressure in hPa)
    char pov_p[64];
    snprintf(pov_p, sizeof(pov_p), "POV,P,%.2f", staticPressurePa / 100.0f);
    String pov_p_nmea = addNmeaChecksum(pov_p);

    // Construct OpenVario $POV,E sentence (TE variometer)
    char pov_e[64];
    snprintf(pov_e, sizeof(pov_e), "POV,E,%.2f,0.00,,", teVario);
    String pov_e_nmea = addNmeaChecksum(pov_e);

    // Output for Arduino Serial Plotter (instead of raw NMEA text)
    Serial.print("Altitude:");
    Serial.print(teKalman.getAltitude());
    Serial.print("\tVario:");
    Serial.println(teVario);

    // Send NMEA over Bluetooth for XCSoar!
    SerialBT.println(pov_p_nmea);
    SerialBT.println(pov_e_nmea);

    lastUpdate = now;
  }
}
