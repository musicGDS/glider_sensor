# Minimum Glider Variometer (Pocket Vario)
This document contains the parts list and the wiring schematics for building a super compact, "Minimum" version of your ESP32-based glider sensor platform. This focuses entirely on delivering a zero-lag audio variometer and sending altitude to XCSoar via Bluetooth.

## 1. Parts List

| Component | Quantity | Description / Purpose |
| :--- | :---: | :--- |
| **ESP32 Development Board** | 1 | The main microcontroller. A standard 30-pin or 38-pin ESP32 DevKit V1 is recommended due to its integrated Bluetooth. |
| **MS5611 Barometric Sensor** | 1 | High-precision absolute pressure sensor for Barometric Altitude and Variometer pressure sensing. |
| **MPU6050 IMU Module** | 1 | Inertial Measurement Unit providing a Z-axis accelerometer to merge with the pressure sensor for a perfectly zero-lag vario tone. Uses I2C (Address 0x68). |
| **Power Supply / Battery** | 1 | You can power the ESP32 via its Micro-USB/USB-C port using a standard USB power bank or a small 3.7V LiPo battery wired into the board. |

---

## 2. Wiring Schematics

The system uses the **I2C Bus** for both sensors.

### Microcontroller (ESP32) Pinout Reference
*   **VCC / 3V3:** 3.3V Power Out
*   **5V / VIN:** 5V Power In
*   **GND:** Ground
*   **GPIO 21:** I2C SDA (Data)
*   **GPIO 22:** I2C SCL (Clock)

### I2C Sensors Wiring
Both the MS5611 and MPU-6050 share the `SDA` and `SCL` lines.

| Sensor Pin | Connects to ESP32 Pin | Notes |
| :--- | :--- | :--- |
| **MS5611 (Static) - 0x77** |
| VCC | 3V3 | Power |
| GND | GND | Ground |
| SCL/SCLK| GPIO 22 | I2C Clock |
| SDA/SDI | GPIO 21 | I2C Data |
| CSB | VCC (or leave floating) | Default Address 0x77 |
| | | |
| **MPU6050 (IMU) - 0x68** |
| VCC | 3V3 | Power |
| GND | GND | Ground |
| SCL | GPIO 22 | I2C Clock |
| SDA | GPIO 21 | I2C Data |

---

## 3. Plumbing (Pneumatics)

**Total Energy Options:**
* **Uncompensated:** Keep the MS5611 bare inside the cockpit. Pulling back on the stick will trigger a false "lift" beep.
* **Compensated:** Enclose the MS5611 in a tiny airtight box and run a silicone tube directly from that box to your glider's Total Energy (TE) pneumatic probe port on the tail.

## 4. Software Setup (XCSoar Integration)

Once the `main_minimum.cpp` firmware is flashed to your ESP32:
1. Turn on Bluetooth on your device (Phone/Tablet/Kobo running XCSoar).
2. Pair with the device named **`GliderSensor_MIN`**.
3. Open **XCSoar** -> **Config** -> **Devices**.
4. Edit an empty device slot:
   *   **Port:** Select the paired Bluetooth device (`GliderSensor_MIN`).
   *   **Driver:** Select **`OpenVario`**.
