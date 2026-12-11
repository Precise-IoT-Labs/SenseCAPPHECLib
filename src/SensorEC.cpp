/*
 * SensorEC.cpp
 * Copyright (c) 2026 Jesús Bejarano Quesada (preciseiot.com)
 * SPDX-License-Identifier: MIT
 */
#include "SensorEC.h"

bool SensorEC::read() {
  uint16_t r[5];  // 0x0000..0x0004: temp, reserved, EC, salinity, TDS
  if (readInput(REG_TEMPERATURE, r, 5) != MODBUS_OK) return false;
  _temp = decodeTemperature(r[0]);
  _ec = r[2];
  _sal = r[3];
  _tds = r[4];
  _lastReadMs = millis();
  return true;
}

bool SensorEC::readEC(uint16_t &uScm) {
  uint16_t v;
  if (readInput(REG_EC, &v, 1) != MODBUS_OK) return false;
  uScm = _ec = v;
  return true;
}

bool SensorEC::readTemperature(float &degC) {
  uint16_t v;
  if (readInput(REG_TEMPERATURE, &v, 1) != MODBUS_OK) return false;
  degC = _temp = decodeTemperature(v);
  return true;
}

bool SensorEC::readRawAD(uint16_t &raw) {
  return readInput(REG_EC_RAW_AD, &raw, 1) == MODBUS_OK;
}

// S-EC-01 encoding: 0 = external, 1 = onboard, 2 = disabled
ModbusStatus SensorEC::setTempCompensation(TempCompensation mode) {
  uint16_t code;
  switch (mode) {
    case TEMP_COMP_EXTERNAL: code = 0; break;
    case TEMP_COMP_ONBOARD:  code = 1; break;
    case TEMP_COMP_DISABLED: code = 2; break;
    default: return track(MODBUS_INVALID_ARG);
  }
  return writeRegister(REG_TEMP_COMP, code);
}

TempCompensation SensorEC::getTempCompensation() {
  uint16_t v;
  if (readHolding(REG_TEMP_COMP, &v, 1) != MODBUS_OK) return TEMP_COMP_UNKNOWN;
  switch (v) {
    case 0: return TEMP_COMP_EXTERNAL;
    case 1: return TEMP_COMP_ONBOARD;
    case 2: return TEMP_COMP_DISABLED;
  }
  return TEMP_COMP_UNKNOWN;
}

ModbusStatus SensorEC::writeScaled(uint16_t reg, float v, float scale, uint16_t lo, uint16_t hi) {
  long raw = lroundf(v * scale);
  if (raw < lo || raw > hi) return track(MODBUS_INVALID_ARG);
  return writeRegister(reg, (uint16_t)raw);
}

ModbusStatus SensorEC::readScaled(uint16_t reg, float &v, float scale) {
  uint16_t raw;
  ModbusStatus st = readHolding(reg, &raw, 1);
  if (st == MODBUS_OK) v = raw / scale;
  return st;
}

ModbusStatus SensorEC::setECTempCoefficient(float p) { return writeScaled(REG_EC_TEMP_COEF, p, 10.0f, 0, 100); }
ModbusStatus SensorEC::getECTempCoefficient(float &p) { return readScaled(REG_EC_TEMP_COEF, p, 10.0f); }
ModbusStatus SensorEC::setSalinityCoefficient(float k) { return writeScaled(REG_SALINITY_COEF, k, 100.0f, 0, 100); }
ModbusStatus SensorEC::getSalinityCoefficient(float &k) { return readScaled(REG_SALINITY_COEF, k, 100.0f); }
ModbusStatus SensorEC::setTDSCoefficient(float k) { return writeScaled(REG_TDS_COEF, k, 100.0f, 0, 100); }
ModbusStatus SensorEC::getTDSCoefficient(float &k) { return readScaled(REG_TDS_COEF, k, 100.0f); }
ModbusStatus SensorEC::setElectrodeConstant(float k) { return writeScaled(REG_ELECTRODE_CONST, k, 1000.0f, 500, 1500); }
ModbusStatus SensorEC::getElectrodeConstant(float &k) { return readScaled(REG_ELECTRODE_CONST, k, 1000.0f); }

ModbusStatus SensorEC::calibrate(EcCalPoint point) {
  if (point > EC_CAL_12880) return track(MODBUS_INVALID_ARG);
  return writeRegister(REG_CAL_BASE + point, CALIBRATE_CMD);
}

ModbusStatus SensorEC::readCalibrationValue(EcCalPoint point, uint16_t &value) {
  if (point > EC_CAL_12880) return track(MODBUS_INVALID_ARG);
  return readHolding(REG_CAL_BASE + point, &value, 1);
}
