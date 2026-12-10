# 🚗 AutoLevel: ESP32 Car Tilt, Compass & Altitude Monitor

![Project Status](https://img.shields.io/badge/Status-In%20Development-yellow)
![Platform](https://img.shields.io/badge/Platform-ESP32-blue)
![Language](https://img.shields.io/badge/Language-C%2B%2B%20%2F%20Arduino-green)

**AutoLevel** is an ESP32-based dashboard accessory designed for off-roading, overland navigation, and uneven terrain driving. Using a 10-DOF inertial measurement unit, it calculates real-time vehicle pitch (front-to-back tilt), roll (side-to-side tilt), compass heading, and barometric altitude on a 1.3" OLED display, powered by a rechargeable USB-C Li-ion battery system.

---

## 📋 Table of Contents
- [Features](#-features)
- [Hardware Components & Bill of Materials (BOM)](#-hardware-components--bill-of-materials-bom)
- [Power Stage & Circuit Wiring](#-power-stage--circuit-wiring)
- [Software Setup & Installation](#-software-setup--installation)
- [Calibration & Usage](#-calibration--usage)
- [Repository Structure](#-repository-structure)
- [Future Improvements](#-future-improvements)
- [Team & Acknowledgments](#-team--acknowledgments)

---

## ✨ Features
- **Real-Time Pitch & Roll Tracking:** Measures exact vehicle tilt angles using the MPU6050 6-axis accelerometer and gyroscope inside the GY-87 module.
- **Sensor Fusion Filtering:** Applies a Complementary / Kalman filter to reduce engine vibration noise and gyroscope drift.
- **10-DOF Telemetry:** Uses the onboard HMC5883L magnetometer for digital compass heading and the BMP180 barometer for relative altitude/elevation tracking.
- **1.3" OLED Dashboard UI:** Displays an artificial horizon, live tilt degrees, compass bearing, and visual rollover warnings on a 128×64 display.
- **5-Button Tactical Interface:** Dedicated physical controls for zero-point calibration (tare), screen mode switching, and warning threshold adjustment.
- **Portable Li-ion Battery Backup:** Integrated TP4056 USB-C charging and MT3608 5V boost converter allow cordless operation or seamless backup when the car ignition is off.

---

## 🛠 Hardware Components & Bill of Materials (BOM)

| Category | Component / Specification | Qty | Purpose |
| :--- | :--- | :---: | :--- |
| **Microcontroller** | ESP32 WROOM-32 WiFi+Bluetooth MCU Module (30-Pin) | 1 | Core processing, sensor fusion, and I2C control |
| **IMU & Sensors** | GY-87 10-DOF IMU Module (MPU6050 + HMC5883L + BMP180) | 1 | 3-axis accelerometer, gyroscope, magnetometer, and barometric pressure |
| **Display** | 1.3" 128×64 I2C OLED Display Module (Blue) | 1 | Renders vehicle pitch, roll, artificial horizon, and altitude |
| **Battery** | 500mAh 3.7V 1S Rechargeable Li-ion Battery | 1 | Portable backup/uninterruptible power source |
| **Charging Module** | TP4056 Type-C USB 1A Li-ion Battery Charger | 1 | Safe USB-C charging and battery protection |
| **Voltage Booster** | MT3608 DC-DC 2A Adjustable Step-Up Boost Converter | 1 | Steps up 3.7V Li-ion output to stable 5V for ESP32 |
| **User Controls** | 12×12×12mm Momentary Tactile Pushbutton (4-Pin) | 5 | Zero-point calibration, mode switching, and UI navigation |
| **Power Switch** | Mini Maintained Selector ON/OFF PCB Slide Switch | 1 | Master hardware power cutoff |
| **Prototyping & Wiring** | 9cm × 15cm FR4 Dotted Veroboards (Single & Double Sided), 2.54mm Male/Female Headers (Straight & Right-Angle), 2-Core Twisted Jumper Cable, Flexible Copper Wire (Red/Black) | — | Custom PCB assembly, modular pin mounting, and power routing |

---

## 🔌 Power Stage & Circuit Wiring

### 1. Power Supply Architecture (3.7V Li-ion to 5V Boost)
> **⚠️ Crucial Setup Step:** Before soldering the MT3608 boost converter to the ESP32 `VIN` (5V) pin, power the MT3608 from the battery/TP4056 output and turn its onboard potentiometer while measuring with a multimeter until `VOUT` reads **5.0V**. Exceeding 5.5V can damage the ESP32 regulator.

1. **Battery to Charger:** Connect the `500mAh 3.7V Li-ion` battery `+` and `-` terminals to `B+` and `B-` on the `TP4056` module.
2. **Power Switch:** Wire the `TP4056` `OUT+` pad through the `Mini Slide Switch` to `VIN+` on the `MT3608` boost converter. Connect `OUT-` directly to `VIN-`.
3. **Boost to ESP32:** Connect `MT3608` `VOUT+` (calibrated to 5.0V) to the `ESP32` `VIN` (5V) pin, and `VOUT-` to `ESP32` `GND`.

### 2. I2C Bus & Control Pinout Configuration

Both the **GY-87 10-DOF IMU** and the **1.3" OLED Display** share the ESP32 hardware I2C bus (`GPIO 21` and `GPIO 22`):

| ESP32 Pin | Connected Component Pin | Signal / Function |
| :--- | :--- | :--- |
| `3.3V` | GY-87 `VCC_IN` & OLED `VCC` | 3.3V Regulated Logic Power |
| `GND` | GY-87 `GND`, OLED `GND`, & Button Commons | Common Ground |
| `GPIO 21` | GY-87 `SDA` & OLED `SDA` | I2C Data Line |
| `GPIO 22` | GY-87 `SCL` & OLED `SCL` | I2C Clock Line |
| `GPIO 32` | Tactile Button 1 (`BTN_TARE`) | Zero-Point Tilt Calibration (Internal Pull-up) |
| `GPIO 33` | Tactile Button 2 (`BTN_MODE`) | Cycle Display Views (Horizon / Numeric / Compass) |
| `GPIO 25` | Tactile Button 3 (`BTN_UP`) | Increase Tilt Warning Threshold |
| `GPIO 26` | Tactile Button 4 (`BTN_DOWN`) | Decrease Tilt Warning Threshold |
| `GPIO 27` | Tactile Button 5 (`BTN_RESET`) | Reset Peak Tilt / Altitude Reference |

> **Hardware Note on GY-87 Magnetometer:** On many GY-87 boards, the HMC5883L magnetometer sits on the auxiliary I2C bus of the MPU6050 (`XDA`/`XCL`). Enable `I2C_BYPASS_EN` in your MPU6050 initialization code so the ESP32 can read the HMC5883L directly over `GPIO 21/22`.

---

## 💻 Software Setup & Installation

### 1. Prerequisites
- [Arduino IDE](https://www.arduino.cc/en/software) (v2.x) or [PlatformIO](https://platformio.org/)
- **ESP32 Board Support:** Install `esp32` by Espressif Systems via the Arduino Boards Manager.

### 2. Required Libraries
Install the following libraries via the Arduino Library Manager:
- `Adafruit MPU6050` & `Adafruit Unified Sensor` (Accelerometer & Gyroscope)
- `Adafruit HMC5883 Unified` (Magnetometer / Compass)
- `Adafruit BMP085 Library` (Compatible with the GY-87's BMP180 barometer)
- `Adafruit SH110X` & `Adafruit GFX Library` (For 1.3" 128×64 I2C OLED displays—typically driven by an SH1106 controller; swap for `Adafruit SSD1306` if your specific module uses SSD1306)

### 3. Flashing the Firmware
1. Clone the repository:
   ```bash
   git clone [https://github.com/yourusername/esp32-autolevel-monitor.git](https://github.com/yourusername/esp32-autolevel-monitor.git)
   cd esp32-autolevel-monitor

## 👥 Team & Subsystem Contributions

| Team Member | Primary Engineering Role | Key Deliverables & CEP Responsibilities |
| :--- | :--- | :--- |
| **Abdul Moiz Bari** | Project Lead, Hardware Integration & Embedded Programming | Co-led circuit prototyping, power stage assembly (Li-ion/TP4056/MT3608), and core ESP32 sensor integration firmware. |
| **Hassan Hayat** | Hardware Design & Prototyping | Veroboard layout, component soldering, tactile switch/display wiring, and physical circuit assembly. |
| **Basil Ahmed** | Firmware Development & UI Programming | Sensor fusion filtering, OLED artificial horizon/telemetry rendering, and button state-machine logic. |
| **Muhammad** | Repository & Documentation | GitHub repository architecture, technical documentation, BOM verification, and system testing coordination. |

- **Course:** [Electric Circuit Analysis - EE101] – [Air University Islamabad](https://au.edu.pk/)
