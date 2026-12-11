/*
 * SensorPH.h
 * Copyright (c) 2026 Jesús Bejarano Quesada (preciseiot.com)
 * SPDX-License-Identifier: MIT
 * Driver for the SenseCAP S-pH-01 RS485 pH sensor (Modbus RTU).
 *
 *   0x0000  TEMPERATURE     INT16  0.01 degC   (optional probe temperature)
 *   0x0001  PH              UINT16 0.01 pH     (0..1400)
 *   0x0020  TEMPCOMPENSATEEN       0=external, 1=disabled (default), 2=onboard
 *   0x0030  PHCALIBRAWAD0  write 0xFFFF in pH 4.01 buffer
 *   0x0031  PHCALIBRAWAD1  write 0xFFFF in pH 7.00 buffer
 *   0x0032  PHCALIBRAWAD2  write 0xFFFF in pH 10.01 buffer
 */
#pragma once

#include "SenseCapSensor.h"

#define SENSECAP_PH_DEFAULT_ADDRESS 2

enum PhCalPoint : uint8_t {
  PH_CAL_4_01 = 0,
  PH_CAL_7_00 = 1,
  PH_CAL_10_01 = 2
};

class SensorPH : public SenseCapSensor {
public:
  static const uint16_t REG_PH = 0x0001;
  static const uint16_t REG_CAL_BASE = 0x0030;

  explicit SensorPH(ModbusRTUMaster &bus, uint8_t address = SENSECAP_PH_DEFAULT_ADDRESS)
      : SenseCapSensor(bus, address) {}

  // Reads temperature and pH in one request. Returns true on success;
  // values are then available through pH() / temperature().
  bool read();

  float pH() const { return _ph; }
  float temperature() const { return _temp; }   // degC (needs temp. option)
  uint32_t lastReadMs() const { return _lastReadMs; }

  // Single-value helpers (one Modbus request each).
  bool readPH(float &ph);
  bool readTemperature(float &degC);

  // Temperature compensation source.
  ModbusStatus setTempCompensation(TempCompensation mode);
  TempCompensation getTempCompensation();

  // Calibration: immerse the electrode in the buffer, wait until the reading
  // is stable, then call calibrate() for that point. Stored in the sensor.
  ModbusStatus calibrate(PhCalPoint point);
  // Stored calibration AD value of a point (-2000..2000).
  ModbusStatus readCalibrationAD(PhCalPoint point, int16_t &value);

private:
  float _ph = NAN;
  float _temp = NAN;
  uint32_t _lastReadMs = 0;
};
