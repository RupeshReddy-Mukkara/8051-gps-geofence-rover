# 8051 GPS Geofence Rover

A Bluetooth-controlled differential-drive rover built on an **AT89S52 (8052/8051)** microcontroller featuring live **u-blox NEO-7M GPS geofencing**, **3-speed software PWM**, **overspeed cutoff**, and a **3-second GPS dropout watchdog**—all compiled within Keil C51's **2 KB Flash** and **256-byte internal RAM** limits.

<p align="center">
  <img src="rover1.jpg" alt="Assembled 8051 GPS Geofence Rover" width="650" />
  <img src="rover2.jpg" alt="Assembled 8051 GPS Geofence Rover" width="650" />
</p>

## Key Features
* **3-Timer Concurrent Architecture:** Runs Hardware UART (Bluetooth), Software UART (GPS), and 100 Hz Motor PWM simultaneously without data loss.
* **Live Field Calibration:** Define a custom rectangular geofence on-site via Bluetooth (`A`/`Z` diagonal corners or `C` for an instant ~26 m square) without reflashing.
* **Byte-by-Byte Streaming NMEA Parser:** Parses checksum-verified `$GPRMC` / `$GNRMC` sentences on the fly into 16-bit fixed-point integer coordinates (~1.85 m resolution) using zero `float` math and minimal RAM.
* **Fail-Safe Enforcement:** Automatically halts the motors on geofence breach (2 consecutive out-of-bounds fixes), overspeed (> 5 km/h), or a 3-second GPS signal dropout.
* **Precision Steering:** Continuous `F`/`B` driving across 3 PWM presets (50%, 70%, 100%) and timed 0.1 s `L`/`R` turn pulses.

## Hardware Components
* **Microcontroller:** AT89S52 (11.0592 MHz crystal)
* **GPS Module:** u-blox NEO-7M
* **Bluetooth Module:** HC-05
* **Motor Driver:** L293D Dual H-Bridge
* **Actuators:** 2× DC Geared Motors
* **Power:** 3S 18650 Battery Pack (11.1 V) + 5 V Buck Converter

## System Wiring Schematic

![System Wiring Schematic](schematic.png)

| Module | Module Pin | AT89S52 Pin | Function |
| :--- | :--- | :---: | :--- |
| **HC-05** | `TXD` / `RXD` | `P3.0` / `P3.1` | 9600-baud Hardware UART (Timer 1) |
| **NEO-7M** | `TX` | `P3.2` (`INT0`) | 9600-baud Software UART (INT0 + Timer 0) |
| **L293D** | `IN1`, `IN2` | `P1.0`, `P1.1` | Left motor direction |
| **L293D** | `IN3`, `IN4` | `P1.2`, `P1.3` | Right motor direction |
| **L293D** | `EN1,2`, `EN3,4` | `P1.4`, `P1.5` | 100 Hz Software PWM (Timer 2) |
| **Status LED** | Onboard (Active LOW) | `P2.0` | Drive / fault indicator |

> **Power Note:** Feed 11.1 V directly from the 3S battery pack to L293D `VCC2` (Pin 8) and the buck converter input. Power the AT89S52, HC-05, NEO-7M, and L293D `VCC1` (Pin 16) from the regulated 5.0 V buck output, sharing a single common ground. Unplug `P1.5` before flashing via ISP and remove both `JP4` jumpers during operation.

## 3-Timer Firmware Architecture
1. **Timer 1 (Mode 2, `TH1 = 0xFD`):** Drives the Hardware UART at exact 9600 baud for HC-05 Bluetooth commands and telemetry.
2. **INT0 + Timer 0 (High Priority, Bank 1, `TH0 = 0xA0`):** Synthesizes a zero-drift 9600-baud Software UART on `P3.2`, pushing incoming GPS bytes into a 64-byte circular buffer stored in `IDATA`.
3. **Timer 2 (1 ms Tick, Bank 2, `RCAP2 = 0xFC66`):** Generates 100 Hz 10-step PWM on `P1.4`/`P1.5`, times 0.1 s `L`/`R` turn pulses, and tracks the 3-second GPS dropout watchdog.

## Live Telemetry & Bluetooth Controls (9600 Baud)

The rover streams live fixed-point GPS coordinates (`mm.mmm`) and geofence status (`IN` / `OUT` / `OFF`) every 2.5 seconds over HC-05 Bluetooth:

<p align="center">
  <img src="terminal.jpg" alt="Live Bluetooth Serial Terminal GPS Telemetry" width="280" />
</p>

| Command | Action |
| :---: | :--- |
| `F` / `B` | Drive forward / backward |
| `L` / `R` | Timed 0.1 s left / right turn pulse |
| `S` | Immediate emergency stop |
| `1` / `2` / `3` | Set PWM speed to 50% / 70% / 100% |
| `A` | Lock Corner 1 of custom geofence |
| `Z` | Lock opposite Corner 2 and arm geofence |
| `C` | Arm instant ~26 m × 26 m fence around current position |
| `0` | Disarm geofence and clear faults |
| `P` | Print live GPS coordinates and fence status (`IN` / `OUT` / `OFF`) |


*Course Project — Microprocessor and Microcontrollers*
