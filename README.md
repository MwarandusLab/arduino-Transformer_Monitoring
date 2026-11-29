# Transformer Monitoring (Arduino)

An Arduino sketch that monitors a distribution transformer for **over-voltage, under-voltage and over-temperature**, showing readings on an I2C LCD and flagging fault states.

---

## What it does

Reads transformer voltage through a divider on an analog pin, load current through a current sensor, and temperature, then classifies the condition into normal or a fault state (`HIGH_TEMP`, `OVER_VOLTAGE`, `UNDER_VOLTAGE`) and displays it. A serial link (SoftwareSerial) is included for alerting/telemetry.

## Tech stack

| | |
|---|---|
| MCU | Arduino |
| Sensing | Analog voltage divider, current sensor, temperature |
| Display | I2C LCD (`LiquidCrystal_I2C`) |
| Comms | `SoftwareSerial` |

## Project structure

```
Transformer_Monitoring.ino   Read V/I/temp → classify fault state → LCD + serial
```

## Getting started

1. Open in Arduino IDE; install `LiquidCrystal_I2C`.
2. Calibrate the voltage divider and current-sensor references to your hardware.
3. Upload and watch the LCD / serial output.

---

© MwarandusLab. All rights reserved.
