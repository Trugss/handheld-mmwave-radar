# Portable mmWave radar based on HLK-LD2450

A handheld battery-powered device that detects up to three people with a 24 GHz HLK-LD2450 radar and shows their positions on a 2.42" OLED as a radar map.

The ESP32 receives raw targets from the radar and runs its own tracker: an IMM filter with two Kalman models (standing / walking), Doppler velocity updates, Mahalanobis gating, optimal measurement-to-track assignment and filters for noise, the user's own hands and phantom targets.

## Repository structure

```
firmware/
  radar_ld2450/
    radar_ld2450.ino   ESP32 firmware (Arduino IDE)
3d-print/
  case.scad            enclosure: base, lid, clip retainer, test parts
  lid_pins.scad        spring pins that hold the lid
```

## Hardware

| Part | Notes |
|---|---|
| ESP32-WROOM-32 DevKit | |
| HLK-LD2450 | 24 GHz FMCW radar, UART 256000 baud |
| 2.42" OLED 128x64, SSD1309 | I2C |
| INA3221 module | CH1: battery current, CH2: 5 V line current, 0.1 Ω shunts |
| 18650 charge/boost module with Type-C (1 A) | |
| 18650 Li-ion cell, 2200 mAh | |
| SS12D07 slide switch | power |
| 8.5 x 8.5 mm push button | menu / wake-up |
| 70 x 90 mm perfboard | |

## Wiring

| ESP32 | Connected to |
|---|---|
| GPIO16 (RX2) | LD2450 TX |
| GPIO17 (TX2) | LD2450 RX |
| GPIO21 (SDA) | OLED SDA, INA3221 SDA |
| GPIO22 (SCL) | OLED SCL, INA3221 SCL |
| GPIO27 | button, other side to GND (internal pull-up) |
| 5V, GND | 5 V line after the switch and INA3221 CH2 |

## Firmware

1. Install the ESP32 core in Arduino IDE (Boards Manager: "esp32" by Espressif Systems).
2. Install the **U8g2** library (Library Manager).
3. Open `firmware/radar_ld2450/radar_ld2450.ino`, select **ESP32 Dev Module** and upload.

Serial Monitor at 115200 baud prints tracks, battery and 5 V line measurements.

Controls: short press - next menu item, long press - select. Menu: radar, power screen, range (6 / 4.5 / 3 m), targets (one / up to three), raw points, brightness, sleep. Settings are kept in flash.

## 3D printing

Open `3d-print/case.scad` in [OpenSCAD](https://openscad.org/), set `part` at the top of the file, render (F6) and export STL (F7):

| `part` | Description |
|---|---|
| `"base"` | bottom shell |
| `"lid"` | top cover, already flipped for printing |
| `"cover"` | retainer for the button and switch clips, already flipped for printing |
| `"test"` | optional test plate for the screen window and USB-C cutout |
| `"cage_test"` | optional test piece for the button and switch clips |

`3d-print/lid_pins.scad` produces a plate of six lid pins, printed lying flat.

Material: PETG. The radar sits behind a 1 mm solid wall, no window is needed (`radar_window = false`).
