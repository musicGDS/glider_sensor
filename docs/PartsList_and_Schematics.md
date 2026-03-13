# Glider Variometer & Sensor System
This document contains the parts list and the wiring schematics for building your ESP32-based glider sensor platform. 

## 1. Parts List

| Component | Quantity | Description / Purpose |
| :--- | :---: | :--- |
| **ESP32 Development Board** | 1 | The main microcontroller. A standard 30-pin or 38-pin ESP32 DevKit V1 is recommended due to its integrated Wi-Fi and Bluetooth. |
| **MS5611 Barometric Sensor** | 2 | High-precision absolute pressure sensors. One is used for **Static Pressure** (Ambient Altitude) and one is used for **Total Energy (TE)** (Connecting to the glider's TE probe). |
| **MS4525DO Differential Sensor** | 1 | A digital differential pressure sensor used for **Pitot (Airspeed)**. Usually comes with two ports (high/total pressure and low/static pressure). Make sure to get a 1 PSI range model with I2C support (Address 0x28). |
| **MPU6050 IMU Module** | 1 | Inertial Measurement Unit to provide zero-lag vario fusing, artificial horizon data, and wind correction. Uses I2C (Address 0x68). |
| **DS18B20 Temp Sensor** | 1 | A waterproof 1-wire Outside Air Temperature (OAT) probe for true airspeed calculation and cloudbase estimation. |
| **INA219 Module** | 1 | A voltage and current sensor to monitor the glider's main 12V battery status. Uses I2C (Address 0x40). |
| **PAM8403 Amplifier & Speaker** | 1 | A tiny 5V audio amplifier board paired with a small 8Ω (1W-3W) speaker to provide much louder, clearer variometer audio tones than a simple buzzer. |
| **GPS Module** | 1 | Ublox NEO-6M, NEO-M8N, or ATGM336H. Provides geospatial positioning, ground speed, and backup GPS altitude via NMEA sentences over UART. |
| **Power Supply / Battery** | 1 | You can power the ESP32 via its Micro-USB/USB-C port using a standard USB power bank. Alternatively, if connecting to the glider's 12V system, use a **12V to 5V DC-DC Step-Down Buck Converter**. |
| **Tubing** | - | Metric or Imperial silicone tubing corresponding to your glider's static, pitot, and TE probe ports. |

---

## 2. Wiring Schematics

The system uses two main communication protocols:
1. **I2C Bus** for all three pressure sensors.
2. **UART Serial** for the GPS module.

### Microcontroller (ESP32) Pinout Reference
*   **VCC / 3V3:** 3.3V Power Out
*   **5V / VIN:** 5V Power In (or 5V Power Out if powered via USB)
*   **GND:** Ground
*   **GPIO 21:** I2C SDA (Data)
*   **GPIO 22:** I2C SCL (Clock)
*   **GPIO 16:** UART2 RX (Receive)
*   **GPIO 17:** UART2 TX (Transmit)
*   **GPIO 15:** 1-Wire Data (DS18B20 OAT)
*   **GPIO 25:** PWM Audio Output (to Audio Amplifier)

### I2C Sensors Wiring
All sensors share the `SDA` and `SCL` lines. To prevent the two MS5611 sensors from conflicting, you must change the I2C address of one of them. Find the `CSB` (Chip Select) pad/pin on one of the MS5611 breakout boards and solder/jump it to `GND`. This changes its address from `0x77` to `0x76`.

| Sensor Pin | Connects to ESP32 Pin | Notes |
| :--- | :--- | :--- |
| **MS5611 (Static) - 0x77** |
| VCC | 3V3 | Power |
| GND | GND | Ground |
| SCL/SCLK| GPIO 22 | I2C Clock |
| SDA/SDI | GPIO 21 | I2C Data |
| CSB | VCC (or leave floating) | Default Address 0x77 |
| | | |
| **MS5611 (TE) - 0x76** |
| VCC | 3V3 | Power |
| GND | GND | Ground |
| SCL/SCLK| GPIO 22 | I2C Clock |
| SDA/SDI | GPIO 21 | I2C Data |
| **CSB** | **GND** | **Changes Address to 0x76** |
| | | |
| **MS4525DO (Pitot) - 0x28** |
| VCC | 3V3 (or 5V if required) | Check your specific module's voltage rating. |
| GND | GND | Ground |
| SCL | GPIO 22 | I2C Clock |
| SDA | GPIO 21 | I2C Data |
| | | |
| **MPU6050 (IMU) - 0x68** |
| VCC | 3V3 | Power |
| GND | GND | Ground |
| SCL | GPIO 22 | I2C Clock |
| SDA | GPIO 21 | I2C Data |
| | | |
| **INA219 (Battery) - 0x40** |
| VCC | 3V3 | Power |
| GND | GND | Ground |
| SCL | GPIO 22 | I2C Clock |
| SDA | GPIO 21 | I2C Data |
| VIN+ | 12V Battery POSITIVE | Glider main battery |
| VIN- | 12V Battery Load | Connected to the load/ESP32 convertor |

### General Sensors (Non-I2C)

| Sensor Pin | Connects to ESP32 Pin | Notes |
| :--- | :--- | :--- |
| **DS18B20 (Temperature)** |
| VDD | 3V3 | Power |
| GND | GND | Ground |
| DQ | **GPIO 15** | Need a 4.7kΩ pull-up resistor between VDD and DQ! |
| | | |
| **PAM8403 Audio Amplifier** |
| VCC / 5V | 5V / VIN (or 3V3) | Power (Ideally 5V for maximum volume) |
| GND | GND | Ground |
| L or R Input | **GPIO 25** | PWM Audio Signal from ESP32 |
| L- / L+ Out | Speaker | Wire your small speaker to the amplifier output |

### GPS Module Wiring (UART2)
The GPS module communicates via standard serial. Ensure you use the correct voltage for your specific module (most modern modules accept 3.3V to 5V).

| GPS Pin | Connects to ESP32 Pin | Notes |
| :--- | :--- | :--- |
| VCC | 3V3 or 5V | Match module requirement. |
| GND | GND | Ground |
| **TX** | **GPIO 16 (RX2)** | GPS Transmit goes to ESP Receive |
| **RX** | **GPIO 17 (TX2)** | ESP Transmit goes to GPS Receive |

---

## 3. Plumbing (Pneumatics)

1.  **Static MS5611:** Keep this sensor open to the ambient air inside the fuselage, OR if your fuselage is pressurized/sealed improperly, enclose the sensor in a small airtight box and run a tube to the glider's Static port.
2.  **TE MS5611:** Enclose this sensor in an airtight box. Run a tube from this box directly to the **Total Energy (TE) probe** port of your glider.
3.  **Pitot MS4525DO:** This sensor has two ports.
    *   Connect the **high pressure / top port** to the glider's **Pitot tube**.
    *   Connect the **low pressure / bottom port** to the glider's **Static port**.

## 4. Software Setup (XCSoar Integration)

Once the firmware is flashed to your ESP32:
1. Power on the ESP32 setup.
2. Turn on Bluetooth on your device (Phone/Tablet/Kobo running XCSoar).
3. Pair with the device named **`GliderSensor_ESP32`**.
4. Open **XCSoar** -> **Config** -> **Devices**.
5. Edit an empty device slot:
   *   **Port:** Select the paired Bluetooth device (`GliderSensor_ESP32`).
   *   **Baud Rate:** Usually doesn't matter for Bluetooth Serial, but 9600 or 115200 is fine.
   *   **Driver:** Select **`OpenVario`**.
6. XCSoar will automatically begin parsing the $POV,P and $POV,E NMEA sentences for IAS, Baro Altitude, and TE Vario!
