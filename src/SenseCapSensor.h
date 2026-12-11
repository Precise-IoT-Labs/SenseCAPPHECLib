/*
 * SenseCapSensor.h
 * Copyright (c) 2026 Jesús Bejarano Quesada (preciseiot.com)
 * SPDX-License-Identifier: MIT
 * Common base for SenseCAP RS485 water-quality sensors (S-pH-01, S-EC-01).
 * Both sensors share the same communication-settings register block
 * (0x0200..0x0207) and the same 0.01 degC signed temperature format.
 */
#pragma once

#include "ModbusRTUMaster.h"

// Baud-rate codes of register 0x0201 (BAUDRATE).
enum SenseCapBaud : uint16_t {
  SENSECAP_BAUD_1200 = 0,
  SENSECAP_BAUD_2400 = 1,
  SENSECAP_BAUD_4800 = 2,
  SENSECAP_BAUD_9600 = 3,   // factory default
  SENSECAP_BAUD_19200 = 4,
  SENSECAP_BAUD_38400 = 5
};

// Parity codes of register 0x0203 (PARITY).
enum SenseCapParity : uint16_t {
  SENSECAP_PARITY_NONE = 0,  // factory default
  SENSECAP_PARITY_EVEN = 1,
  SENSECAP_PARITY_ODD = 2
};

// Temperature-compensation source. NOTE: the two sensors encode this
// register differently; the sensor classes translate it for you.
enum TempCompensation : uint8_t {
  TEMP_COMP_EXTERNAL = 0,   // external temperature sensor
  TEMP_COMP_ONBOARD,        // probe's own temperature sensor
  TEMP_COMP_DISABLED,
  TEMP_COMP_UNKNOWN
};

// Content of registers 0x0200..0x0207.
struct SenseCapCommConfig {
  uint16_t slaveAddress;
  uint16_t baudCode;            // SenseCapBaud
  uint16_t protocol;            // 0 = Modbus RTU
  uint16_t parity;              // SenseCapParity
  uint16_t dataBits;            // 1 = 8 data bits
  uint16_t stopBits;            // 0 = 1 stop bit, 1 = 2 stop bits
  uint16_t responseDelay10ms;   // answer delay in units of 10 ms
  uint16_t activeOutputSec;     // 0 = disabled (MUST be 0 on a shared bus)
};

uint32_t senseCapBaudToBps(uint16_t code);

class SenseCapSensor {
public:
  // Register addresses shared by both sensors
  static const uint16_t REG_TEMPERATURE = 0x0000;
  static const uint16_t REG_TEMP_COMP = 0x0020;
  static const uint16_t REG_SLAVE_ADDRESS = 0x0200;
  static const uint16_t REG_BAUDRATE = 0x0201;
  static const uint16_t REG_PROTOCOL = 0x0202;
  static const uint16_t REG_PARITY = 0x0203;
  static const uint16_t REG_DATABITS = 0x0204;
  static const uint16_t REG_STOPBITS = 0x0205;
  static const uint16_t REG_RESPONSE_DELAY = 0x0206;
  static const uint16_t REG_ACTIVE_OUTPUT = 0x0207;

  static const uint16_t CALIBRATE_CMD = 0xFFFF;  // written to a calib register

  SenseCapSensor(ModbusRTUMaster &bus, uint8_t address) : _bus(bus), _addr(address) {}
  virtual ~SenseCapSensor() {}

  uint8_t address() const { return _addr; }
  void setAddress(uint8_t a) { _addr = a; }  // local only, see setSlaveAddress()

  // Returns true if the sensor answers (reads the slave-address register).
  bool isConnected();

  // Last transaction status and a readable description.
  ModbusStatus lastStatus() const { return _status; }
  const char *lastError() const { return modbusStatusToString(_status); }

  // ---- Communication settings (take effect after the sensor is re-powered) ----
  ModbusStatus readCommConfig(SenseCapCommConfig &cfg);
  // Change the sensor's Modbus address (1..247). The sensor keeps answering
  // on the old address until it is power-cycled.
  ModbusStatus setSlaveAddress(uint8_t newAddress);
  ModbusStatus setBaudRate(SenseCapBaud code);
  ModbusStatus setParity(SenseCapParity parity);
  ModbusStatus setStopBits(uint8_t stopBits);           // 1 or 2
  ModbusStatus setResponseDelay(uint16_t milliseconds); // 0..2550, 10 ms steps
  // Keep 0 on a multi-sensor bus! Non-zero makes the sensor transmit
  // unsolicited frames that collide with other devices.
  ModbusStatus setActiveOutputInterval(uint8_t seconds);

  // Raw register access for anything not wrapped by the library.
  ModbusStatus readHolding(uint16_t reg, uint16_t *dst, uint16_t qty = 1);
  ModbusStatus readInput(uint16_t reg, uint16_t *dst, uint16_t qty = 1);
  ModbusStatus writeRegister(uint16_t reg, uint16_t value);

  static float decodeTemperature(uint16_t raw) { return (int16_t)raw / 100.0f; }

protected:
  ModbusStatus track(ModbusStatus s) { _status = s; return s; }

  ModbusRTUMaster &_bus;
  uint8_t _addr;
  ModbusStatus _status = MODBUS_NOT_STARTED;
};
