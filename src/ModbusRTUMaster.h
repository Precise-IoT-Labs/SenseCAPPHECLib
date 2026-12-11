/*
 * ModbusRTUMaster.h
 * Copyright (c) 2026 Jesús Bejarano Quesada (preciseiot.com)
 * SPDX-License-Identifier: MIT
 * Minimal, dependency-free Modbus RTU master for Arduino-ESP32.
 *
 * Supports the function codes used by the SenseCAP S-pH-01 and S-EC-01
 * sensors: 0x03 (read holding), 0x04 (read input), 0x06 (write single),
 * 0x10 (write multiple).
 *
 * Designed for the Waveshare ESP32-S3-Relay-6CH board, whose isolated RS485
 * transceiver switches direction automatically (no DE/RE pin needed).
 * An optional DE/RE pin is supported for other boards.
 */
#pragma once

#include <Arduino.h>

#if defined(ESP32)
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#endif

// ---- Waveshare ESP32-S3-Relay-6CH RS485 pins (from the Waveshare wiki) ----
#ifndef WS_RS485_TX_PIN
#define WS_RS485_TX_PIN 17
#endif
#ifndef WS_RS485_RX_PIN
#define WS_RS485_RX_PIN 18
#endif

// Result of a Modbus transaction.
enum ModbusStatus : uint8_t {
  MODBUS_OK = 0,
  MODBUS_TIMEOUT,         // no (or incomplete) answer from the slave
  MODBUS_CRC_ERROR,       // answer received but CRC did not match
  MODBUS_BAD_RESPONSE,    // wrong slave id / function / length / echo
  MODBUS_EXCEPTION,       // slave answered with an exception (see lastException())
  MODBUS_INVALID_ARG,     // bad argument passed by the caller
  MODBUS_NOT_STARTED,     // begin() was not called
  MODBUS_BUSY             // bus mutex could not be taken
};

const char *modbusStatusToString(ModbusStatus s);

class ModbusRTUMaster {
public:
  static const uint8_t MAX_REGS = 32;  // max registers per request

  ModbusRTUMaster();

  // Start the bus on a HardwareSerial port (e.g. Serial1).
  // Defaults match the ESP32-S3-Relay-6CH and the sensors' factory settings
  // (9600 bps, 8N1).
  void begin(HardwareSerial &port,
             uint32_t baud = 9600,
             int8_t rxPin = WS_RS485_RX_PIN,
             int8_t txPin = WS_RS485_TX_PIN,
             uint32_t config = SERIAL_8N1,
             int8_t dePin = -1);

  // Use an already-initialised Stream (advanced / testing). The baud rate is
  // needed to compute Modbus inter-frame timing.
  void begin(Stream &stream, uint32_t baud, int8_t dePin = -1);

  // Response timeout in ms (default 300 ms). Increase it if the sensor's
  // RESPONSEDELAY register is non-zero.
  void setTimeout(uint16_t ms) { _timeoutMs = ms; }
  uint16_t timeout() const { return _timeoutMs; }

  // Number of extra attempts after a failed transaction (default 2).
  void setRetries(uint8_t n) { _retries = n; }

  // Optional debug output of every frame (pass nullptr to disable).
  void setDebug(Print *out) { _debug = out; }

  // ---- Function codes ----
  ModbusStatus readHoldingRegisters(uint8_t id, uint16_t addr, uint16_t qty, uint16_t *dst);
  ModbusStatus readInputRegisters(uint8_t id, uint16_t addr, uint16_t qty, uint16_t *dst);
  ModbusStatus writeSingleRegister(uint8_t id, uint16_t addr, uint16_t value);
  ModbusStatus writeMultipleRegisters(uint8_t id, uint16_t addr, uint16_t qty, const uint16_t *src);

  // Exception code of the last MODBUS_EXCEPTION result (1..11).
  uint8_t lastException() const { return _lastException; }

  // Public helper: Modbus CRC16 (poly 0xA001, init 0xFFFF).
  static uint16_t crc16(const uint8_t *buf, size_t len);

private:
  ModbusStatus readRegisters(uint8_t fc, uint8_t id, uint16_t addr, uint16_t qty, uint16_t *dst);
  ModbusStatus transaction(const uint8_t *req, size_t reqLen,
                           uint8_t *resp, size_t expectedLen, size_t &gotLen);
  ModbusStatus transactionOnce(const uint8_t *req, size_t reqLen,
                               uint8_t *resp, size_t expectedLen, size_t &gotLen);
  void sendFrame(const uint8_t *buf, size_t len);
  size_t receiveFrame(uint8_t *buf, size_t expectedLen);
  void waitInterFrame();
  void dump(const char *tag, const uint8_t *buf, size_t len);
  bool lock();
  void unlock();

  Stream *_stream = nullptr;
  int8_t _dePin = -1;
  uint32_t _baud = 9600;
  uint32_t _charTimeUs = 1146;     // 11 bits @ 9600
  uint32_t _t35Us = 4011;          // 3.5 char times (min 1750us above 19200)
  uint16_t _timeoutMs = 300;
  uint8_t _retries = 2;
  uint8_t _lastException = 0;
  uint32_t _lastActivityUs = 0;
  Print *_debug = nullptr;
#if defined(ESP32)
  SemaphoreHandle_t _mutex = nullptr;
#endif
};
