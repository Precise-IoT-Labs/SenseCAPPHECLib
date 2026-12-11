# SenseCAPPHECLib

An Arduino library for reading a **SenseCAP S-pH-01** pH sensor and a **SenseCAP S-EC-01** EC/TDS/salinity sensor over **RS485 Modbus RTU** on the **Waveshare ESP32-S3-Relay-6CH** board.

- It includes its own Modbus RTU master, so it has no external dependencies. The master supports FC 03, 04, 06 and 16, CRC16, 3.5-character frame gaps, retries, exception decoding, and a FreeRTOS mutex so you can call it from several tasks.
- The defaults match the board: UART1 with **RX = GPIO18** and **TX = GPIO17**. The board's isolated transceiver switches direction on its own, so no DE/RE pin is needed. An optional DE pin is supported for other boards.
- The defaults also match the sensors' factory serial settings: **9600 bps, 8N1**.
- The default node addresses in this library are **pH = 2** and **EC = 3**.

## Installation

1. In the Arduino IDE, open the Library Manager, search for **SenseCAPPHECLib** and click *Install*. Alternatively, download a release zip from https://github.com/Precise-IoT-Labs/SenseCAPPHECLib and use *Sketch → Include Library → Add .ZIP Library…*. With PlatformIO, add `lib_deps = https://github.com/Precise-IoT-Labs/SenseCAPPHECLib.git#1.0.0` to `platformio.ini`.
2. Install the **esp32 by Espressif Systems** board package. The library compiles without warnings on 2.0.12 (the version Waveshare recommends) and on 3.0.7.
3. Select the board **ESP32S3 Dev Module**.

## Wiring

| Sensor wire | Connect to |
|---|---|
| Yellow (T+ / A) | RS485 **A+** on the board |
| White (T− / B) | RS485 **B−** on the board |
| Red (V+) | 3.9–30 V DC supply + (for example 12 or 24 V) |
| Black (GND) | Supply − |

Both sensors connect in parallel on the same A/B pair. On long cables, fit the board's 120 Ω termination jumper.

## ⚠️ One-time setup: give each sensor its own address

Both sensors leave the factory at **address 1**, so they cannot share the bus until you change their addresses:

1. Connect **only the pH sensor**, then run `examples/SetSensorAddress` and type `2`.
2. Power-cycle the sensor. The new address takes effect only after a restart.
3. Repeat with **only the EC sensor** and type `3`.
4. Connect both sensors and run `examples/ReadPhEc`.

If you forget a sensor's settings, you can reset it to factory defaults. On the EC sensor, open the transmitter and hold SW1-SET for more than 3 seconds. The pH sensor has a similar key.

## Usage

```cpp
#include <SenseCAPPHECLib.h>

ModbusRTUMaster bus;
SensorPH ph(bus, 2);
SensorEC ec(bus, 3);

void setup() {
  Serial.begin(115200);
  bus.begin(Serial1);            // 9600 8N1, RX=18, TX=17
}

void loop() {
  if (ph.read()) Serial.printf("pH %.2f\n", ph.pH());
  if (ec.read()) Serial.printf("EC %u uS/cm, TDS %u mg/L, %.2f C\n",
                               (unsigned)ec.ec(), (unsigned)ec.tds(), ec.temperature());
  else Serial.println(ec.lastError());
  delay(2000);
}
```

### API summary

**`ModbusRTUMaster`**

| Method | What it does |
|---|---|
| `begin(Serial1, baud=9600, rx=18, tx=17, config=SERIAL_8N1, dePin=-1)` | Starts the RS485 bus |
| `setTimeout(ms)` | Sets the response timeout (default 300 ms). Raise it if the sensor's RESPONSEDELAY is set. |
| `setRetries(n)` | Sets how many times a failed request is retried (default 2) |
| `setDebug(&Serial)` | Prints every frame as hex |
| `readHoldingRegisters()`, `readInputRegisters()`, `writeSingleRegister()`, `writeMultipleRegisters()` | Raw Modbus access |

**`SensorPH`** (S-pH-01)

| Method | What it does |
|---|---|
| `read()`, then `pH()` and `temperature()` | One request returns both values. Temperature is only available on probes with the temperature option. |
| `readPH(float&)`, `readTemperature(float&)` | Reads a single value |
| `setTempCompensation(TEMP_COMP_EXTERNAL / TEMP_COMP_ONBOARD / TEMP_COMP_DISABLED)`, `getTempCompensation()` | Sets or reads the temperature-compensation source |
| `calibrate(PH_CAL_4_01 / PH_CAL_7_00 / PH_CAL_10_01)` | Runs a calibration point (writes 0xFFFF to 0x0030/31/32) |
| `readCalibrationAD(point, int16_t&)` | Reads the stored calibration value for a point |

**`SensorEC`** (S-EC-01)

| Method | What it does |
|---|---|
| `read()`, then `ec()` (µS/cm), `ec_mScm()`, `tds()` (mg/L), `salinity()` (mg/L), `temperature()` | One request returns all values |
| `readEC()`, `readTemperature()`, `readRawAD()` | Reads a single value |
| `setTempCompensation()`, `getTempCompensation()` | Sets or reads the temperature-compensation source |
| `set/getECTempCoefficient(%/°C)` | EC temperature coefficient: 0–10 %/°C, default 2.0 |
| `set/getSalinityCoefficient(k)` | Salinity coefficient: 0–1, default 0.55 |
| `set/getTDSCoefficient(k)` | TDS coefficient: 0–1, default 0.50 |
| `set/getElectrodeConstant(k)` | Electrode cell constant: 0.5–1.5, default 1.000 |
| `calibrate(EC_CAL_1413 / EC_CAL_12880)`, `readCalibrationValue()` | Runs a calibration point or reads its stored value |

**Methods on both sensor classes** (from `SenseCapSensor`)

| Method | What it does |
|---|---|
| `isConnected()` | Checks that the sensor answers |
| `lastStatus()`, `lastError()` | Result of the last request |
| `readCommConfig()` | Reads the serial settings |
| `setSlaveAddress()`, `setBaudRate()`, `setParity()`, `setStopBits()`, `setResponseDelay()` | Change the serial settings. Changes take effect after the sensor is power-cycled. |
| `setActiveOutputInterval()` | **Keep this at 0 on a shared bus.** A non-zero value makes the sensor send data on its own, which collides with the other sensor. |
| `readHolding()`, `readInput()`, `writeRegister()` | Raw register access |

> **Note:** The two sensors number the temperature-compensation register (0x0020) differently. On the pH sensor, 0 = external, 1 = disabled, 2 = onboard. On the EC sensor, 0 = external, 1 = onboard, 2 = disabled. The library converts the `TempCompensation` enum to the right value for each sensor.

## Register maps used

| Sensor | Register | Content | Scaling |
|---|---|---|---|
| pH | 0x0000 (input) | Temperature | int16 ÷ 100 °C |
| pH | 0x0001 (input) | pH | uint16 ÷ 100 |
| EC | 0x0000 (input) | Temperature | int16 ÷ 100 °C |
| EC | 0x0002 (input) | EC | µS/cm |
| EC | 0x0003 (input) | Salinity | mg/L |
| EC | 0x0004 (input) | TDS | mg/L |
| EC | 0x0008 (input) | Raw AD | 0–4000 |
| Both | 0x0200–0x0207 (holding) | Address, baud, protocol, parity, data bits, stop bits, response delay, active output | — |

## Relay pins on the ESP32-S3-Relay-6CH (for your control logic)

| Output | GPIO |
|---|---|
| CH1 | 1 |
| CH2 | 2 |
| CH3 | 41 |
| CH4 | 42 |
| CH5 | 45 |
| CH6 | 46 |
| Buzzer | 21 |
| WS2812 RGB LED | 38 |
| BOOT button | 0 |

## Troubleshooting

- **Timeout:**
  - Check that A and B aren't swapped and that the sensor is powered.
  - Check that each sensor's address is unique.
  - Turn on `bus.setDebug(&Serial)` to see the frames.
- **CRC errors:** Use twisted-pair cable, fit the 120 Ω jumper, and keep only one ground reference.
- **Readings freeze while calibrating the EC sensor with its buttons:** This is expected. The sensor doesn't communicate while it is in button-calibration mode.