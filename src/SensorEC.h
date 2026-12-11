/*
 * SensorEC.h
 * Copyright (c) 2026 Jesús Bejarano Quesada (preciseiot.com)
 * SPDX-License-Identifier: MIT
 * Driver for the SenseCAP S-EC-01 RS485 EC / TDS / salinity sensor
 * (Modbus RTU).
 *
 *   0x0000  TEMPERATURE   INT16  0.01 degC
 *   0x0002  EC            UINT16 uS/cm   (0..20000)
 *   0x0003  SALINITY      UINT16 mg/L    (= EC * SALINITYCOFF)
 *   0x0004  TDS           UINT16 mg/L    (= EC * TDSCOFF)
 *   0x0008  ECRAWAD       UINT16 raw AD  (0..4000)
 *   0x0020  TEMPCOMPENSATEEN     0=external, 1=onboard (default 0), 2=disabled
 *   0x0022  ECTEMPCOFF    0..100 -> 0.0..10.0 %/degC (default 20 = 2.0 %)
 *   0x0023  SALINITYCOFF  0..100 -> 0.00..1.00       (default 55)
 *   0x0024  TDSCOFF       0..100 -> 0.00..1.00       (default 50)
 *   0x0025  ELECTRODECONSTANT 500..1500 -> 0.500..1.500 (default 1000)
 *   0x0030  ECCALIB_1413   write 0xFFFF in 1413 uS/cm solution
 *   0x0031  ECCALIB_12880  write 0xFFFF in 12880 uS/cm solution
 */
#pragma once

#include "SenseCapSensor.h"

#define SENSECAP_EC_DEFAULT_ADDRESS 3

enum EcCalPoint : uint8_t {
  EC_CAL_1413 = 0,    // 1413 uS/cm standard solution
  EC_CAL_12880 = 1    // 12880 uS/cm standard solution
};

class SensorEC : public SenseCapSensor {
public:
  static const uint16_t REG_EC = 0x0002;
  static const uint16_t REG_SALINITY = 0x0003;
  static const uint16_t REG_TDS = 0x0004;
  static const uint16_t REG_EC_RAW_AD = 0x0008;
  static const uint16_t REG_EC_TEMP_COEF = 0x0022;
  static const uint16_t REG_SALINITY_COEF = 0x0023;
  static const uint16_t REG_TDS_COEF = 0x0024;
  static const uint16_t REG_ELECTRODE_CONST = 0x0025;
  static const uint16_t REG_CAL_BASE = 0x0030;

  explicit SensorEC(ModbusRTUMaster &bus, uint8_t address = SENSECAP_EC_DEFAULT_ADDRESS)
      : SenseCapSensor(bus, address) {}

  // Reads temperature, EC, salinity and TDS in one request.
  bool read();

  float temperature() const { return _temp; }     // degC
  uint16_t ec() const { return _ec; }             // uS/cm
  float ec_mScm() const { return _ec / 1000.0f; } // mS/cm (= dS/m)
  uint16_t salinity() const { return _sal; }      // mg/L
  uint16_t tds() const { return _tds; }           // mg/L (ppm)
  uint32_t lastReadMs() const { return _lastReadMs; }

  // Single-value helpers
  bool readEC(uint16_t &uScm);
  bool readTemperature(float &degC);
  bool readRawAD(uint16_t &raw);

  // Temperature compensation source.
  ModbusStatus setTempCompensation(TempCompensation mode);
  TempCompensation getTempCompensation();

  // Coefficients (stored in the sensor's non-volatile memory).
  ModbusStatus setECTempCoefficient(float percentPerDegC);  // 0.0 .. 10.0
  ModbusStatus getECTempCoefficient(float &percentPerDegC);
  ModbusStatus setSalinityCoefficient(float k);             // 0.00 .. 1.00
  ModbusStatus getSalinityCoefficient(float &k);
  ModbusStatus setTDSCoefficient(float k);                  // 0.00 .. 1.00
  ModbusStatus getTDSCoefficient(float &k);
  ModbusStatus setElectrodeConstant(float k);               // 0.500 .. 1.500
  ModbusStatus getElectrodeConstant(float &k);

  // Calibration: immerse the electrode in the standard solution (~25 degC),
  // wait for temperature/EC to settle, then call calibrate() for that point.
  ModbusStatus calibrate(EcCalPoint point);
  ModbusStatus readCalibrationValue(EcCalPoint point, uint16_t &value);

private:
  ModbusStatus writeScaled(uint16_t reg, float v, float scale, uint16_t lo, uint16_t hi);
  ModbusStatus readScaled(uint16_t reg, float &v, float scale);

  float _temp = NAN;
  uint16_t _ec = 0, _sal = 0, _tds = 0;
  uint32_t _lastReadMs = 0;
};
