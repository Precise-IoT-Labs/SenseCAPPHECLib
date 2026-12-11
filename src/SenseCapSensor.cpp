/*
 * SenseCapSensor.cpp
 * Copyright (c) 2026 Jesús Bejarano Quesada (preciseiot.com)
 * SPDX-License-Identifier: MIT
 */
#include "SenseCapSensor.h"

uint32_t senseCapBaudToBps(uint16_t code) {
  switch (code) {
    case SENSECAP_BAUD_1200:  return 1200;
    case SENSECAP_BAUD_2400:  return 2400;
    case SENSECAP_BAUD_4800:  return 4800;
    case SENSECAP_BAUD_9600:  return 9600;
    case SENSECAP_BAUD_19200: return 19200;
    case SENSECAP_BAUD_38400: return 38400;
  }
  return 0;
}

bool SenseCapSensor::isConnected() {
  uint16_t v;
  return readHolding(REG_SLAVE_ADDRESS, &v, 1) == MODBUS_OK;
}

ModbusStatus SenseCapSensor::readHolding(uint16_t reg, uint16_t *dst, uint16_t qty) {
  return track(_bus.readHoldingRegisters(_addr, reg, qty, dst));
}

ModbusStatus SenseCapSensor::readInput(uint16_t reg, uint16_t *dst, uint16_t qty) {
  return track(_bus.readInputRegisters(_addr, reg, qty, dst));
}

ModbusStatus SenseCapSensor::writeRegister(uint16_t reg, uint16_t value) {
  return track(_bus.writeSingleRegister(_addr, reg, value));
}

ModbusStatus SenseCapSensor::readCommConfig(SenseCapCommConfig &cfg) {
  uint16_t r[8];
  ModbusStatus st = readHolding(REG_SLAVE_ADDRESS, r, 8);
  if (st != MODBUS_OK) return st;
  cfg.slaveAddress = r[0];
  cfg.baudCode = r[1];
  cfg.protocol = r[2];
  cfg.parity = r[3];
  cfg.dataBits = r[4];
  cfg.stopBits = r[5];
  cfg.responseDelay10ms = r[6];
  cfg.activeOutputSec = r[7];
  return st;
}

ModbusStatus SenseCapSensor::setSlaveAddress(uint8_t newAddress) {
  if (newAddress < 1 || newAddress > 247) return track(MODBUS_INVALID_ARG);
  return writeRegister(REG_SLAVE_ADDRESS, newAddress);
}

ModbusStatus SenseCapSensor::setBaudRate(SenseCapBaud code) {
  if (code > SENSECAP_BAUD_38400) return track(MODBUS_INVALID_ARG);
  return writeRegister(REG_BAUDRATE, code);
}

ModbusStatus SenseCapSensor::setParity(SenseCapParity parity) {
  if (parity > SENSECAP_PARITY_ODD) return track(MODBUS_INVALID_ARG);
  return writeRegister(REG_PARITY, parity);
}

ModbusStatus SenseCapSensor::setStopBits(uint8_t stopBits) {
  if (stopBits != 1 && stopBits != 2) return track(MODBUS_INVALID_ARG);
  return writeRegister(REG_STOPBITS, stopBits - 1);
}

ModbusStatus SenseCapSensor::setResponseDelay(uint16_t milliseconds) {
  if (milliseconds > 2550) return track(MODBUS_INVALID_ARG);
  return writeRegister(REG_RESPONSE_DELAY, milliseconds / 10);
}

ModbusStatus SenseCapSensor::setActiveOutputInterval(uint8_t seconds) {
  return writeRegister(REG_ACTIVE_OUTPUT, seconds);
}
