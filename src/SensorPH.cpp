/*
 * SensorPH.cpp
 * Copyright (c) 2026 Jesús Bejarano Quesada (preciseiot.com)
 * SPDX-License-Identifier: MIT
 */
#include "SensorPH.h"

bool SensorPH::read() {
  uint16_t r[2];
  if (readInput(REG_TEMPERATURE, r, 2) != MODBUS_OK) return false;
  _temp = decodeTemperature(r[0]);
  _ph = r[1] / 100.0f;
  _lastReadMs = millis();
  return true;
}

bool SensorPH::readPH(float &ph) {
  uint16_t v;
  if (readInput(REG_PH, &v, 1) != MODBUS_OK) return false;
  ph = _ph = v / 100.0f;
  return true;
}

bool SensorPH::readTemperature(float &degC) {
  uint16_t v;
  if (readInput(REG_TEMPERATURE, &v, 1) != MODBUS_OK) return false;
  degC = _temp = decodeTemperature(v);
  return true;
}

// S-pH-01 encoding: 0 = external, 1 = disabled, 2 = onboard
ModbusStatus SensorPH::setTempCompensation(TempCompensation mode) {
  uint16_t code;
  switch (mode) {
    case TEMP_COMP_EXTERNAL: code = 0; break;
    case TEMP_COMP_DISABLED: code = 1; break;
    case TEMP_COMP_ONBOARD:  code = 2; break;
    default: return track(MODBUS_INVALID_ARG);
  }
  return writeRegister(REG_TEMP_COMP, code);
}

TempCompensation SensorPH::getTempCompensation() {
  uint16_t v;
  if (readHolding(REG_TEMP_COMP, &v, 1) != MODBUS_OK) return TEMP_COMP_UNKNOWN;
  switch (v) {
    case 0: return TEMP_COMP_EXTERNAL;
    case 1: return TEMP_COMP_DISABLED;
    case 2: return TEMP_COMP_ONBOARD;
  }
  return TEMP_COMP_UNKNOWN;
}

ModbusStatus SensorPH::calibrate(PhCalPoint point) {
  if (point > PH_CAL_10_01) return track(MODBUS_INVALID_ARG);
  return writeRegister(REG_CAL_BASE + point, CALIBRATE_CMD);
}

ModbusStatus SensorPH::readCalibrationAD(PhCalPoint point, int16_t &value) {
  if (point > PH_CAL_10_01) return track(MODBUS_INVALID_ARG);
  uint16_t v;
  ModbusStatus st = readHolding(REG_CAL_BASE + point, &v, 1);
  if (st == MODBUS_OK) value = (int16_t)v;
  return st;
}
