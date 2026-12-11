/*
 * ModbusRTUMaster.cpp
 * Copyright (c) 2026 Jesús Bejarano Quesada (preciseiot.com)
 * SPDX-License-Identifier: MIT
 */
#include "ModbusRTUMaster.h"

const char *modbusStatusToString(ModbusStatus s) {
  switch (s) {
    case MODBUS_OK:           return "OK";
    case MODBUS_TIMEOUT:      return "timeout (no answer)";
    case MODBUS_CRC_ERROR:    return "CRC error";
    case MODBUS_BAD_RESPONSE: return "bad response";
    case MODBUS_EXCEPTION:    return "slave exception";
    case MODBUS_INVALID_ARG:  return "invalid argument";
    case MODBUS_NOT_STARTED:  return "bus not started";
    case MODBUS_BUSY:         return "bus busy";
  }
  return "unknown";
}

ModbusRTUMaster::ModbusRTUMaster() {}

void ModbusRTUMaster::begin(HardwareSerial &port, uint32_t baud, int8_t rxPin,
                            int8_t txPin, uint32_t config, int8_t dePin) {
#if defined(ESP32)
  port.begin(baud, config, rxPin, txPin);
#else
  (void)rxPin; (void)txPin;
  port.begin(baud, config);
#endif
  begin(static_cast<Stream &>(port), baud, dePin);
}

void ModbusRTUMaster::begin(Stream &stream, uint32_t baud, int8_t dePin) {
  _stream = &stream;
  _baud = baud ? baud : 9600;
  _dePin = dePin;
  // 1 start + 8 data + parity/stop ~ 11 bits per character (conservative).
  _charTimeUs = (11UL * 1000000UL) / _baud;
  // Modbus spec: 3.5 char times, fixed at 1750us above 19200 bps.
  _t35Us = (_baud > 19200) ? 1750 : (_charTimeUs * 7) / 2;
  if (_dePin >= 0) {
    pinMode(_dePin, OUTPUT);
    digitalWrite(_dePin, LOW);  // receive
  }
#if defined(ESP32)
  if (!_mutex) _mutex = xSemaphoreCreateMutex();
#endif
  _lastActivityUs = micros();
}

uint16_t ModbusRTUMaster::crc16(const uint8_t *buf, size_t len) {
  uint16_t crc = 0xFFFF;
  for (size_t i = 0; i < len; i++) {
    crc ^= buf[i];
    for (uint8_t b = 0; b < 8; b++) {
      if (crc & 0x0001) crc = (crc >> 1) ^ 0xA001;
      else crc >>= 1;
    }
  }
  return crc;  // low byte is transmitted first
}

bool ModbusRTUMaster::lock() {
#if defined(ESP32)
  if (_mutex) return xSemaphoreTake(_mutex, pdMS_TO_TICKS(_timeoutMs * (_retries + 2) + 100)) == pdTRUE;
#endif
  return true;
}

void ModbusRTUMaster::unlock() {
#if defined(ESP32)
  if (_mutex) xSemaphoreGive(_mutex);
#endif
}

void ModbusRTUMaster::dump(const char *tag, const uint8_t *buf, size_t len) {
  if (!_debug) return;
  _debug->print(tag);
  for (size_t i = 0; i < len; i++) {
    _debug->print(' ');
    if (buf[i] < 0x10) _debug->print('0');
    _debug->print(buf[i], HEX);
  }
  _debug->println();
}

void ModbusRTUMaster::waitInterFrame() {
  // Keep at least 3.5 character times of silence between frames.
  while ((uint32_t)(micros() - _lastActivityUs) < _t35Us) {
    delayMicroseconds(100);
  }
}

void ModbusRTUMaster::sendFrame(const uint8_t *buf, size_t len) {
  // Drop any stale bytes (noise, late answers) before a new request.
  while (_stream->available()) _stream->read();
  waitInterFrame();
  if (_dePin >= 0) {
    digitalWrite(_dePin, HIGH);
    delayMicroseconds(50);
  }
  _stream->write(buf, len);
  _stream->flush();  // wait until the last byte has left the UART
  if (_dePin >= 0) {
    delayMicroseconds(_charTimeUs / 2 + 10);
    digitalWrite(_dePin, LOW);
  }
  _lastActivityUs = micros();
  dump("TX:", buf, len);
}

// Reads a response frame. The frame is re-synchronised on the slave id and
// function code of the request (buf[0], buf[1] are pre-set by the caller) so
// stray leading bytes on the line are ignored. Returns number of bytes read.
size_t ModbusRTUMaster::receiveFrame(uint8_t *buf, size_t expectedLen) {
  const uint8_t id = buf[0];
  const uint8_t fc = buf[1];
  size_t n = 0;
  size_t want = expectedLen;
  uint32_t start = millis();

  while ((uint32_t)(millis() - start) < _timeoutMs) {
    if (!_stream->available()) {
      delay(1);  // yield to other tasks
      continue;
    }
    uint8_t c = (uint8_t)_stream->read();
    _lastActivityUs = micros();

    if (n == 0 && c != id) continue;                         // resync on id
    if (n == 1 && c != fc && c != (uint8_t)(fc | 0x80)) {     // resync on fc
      n = (c == id) ? 1 : 0;
      continue;
    }
    buf[n++] = c;
    if (n == 2 && (c & 0x80)) want = 5;                       // exception frame
    if (n >= want) break;
  }
  return n;
}

ModbusStatus ModbusRTUMaster::transactionOnce(const uint8_t *req, size_t reqLen,
                                              uint8_t *resp, size_t expectedLen,
                                              size_t &gotLen) {
  sendFrame(req, reqLen);
  if (req[0] == 0) {  // broadcast: no answer
    gotLen = 0;
    return MODBUS_OK;
  }
  resp[0] = req[0];
  resp[1] = req[1];
  gotLen = receiveFrame(resp, expectedLen);
  if (gotLen) dump("RX:", resp, gotLen);

  if (gotLen < 5) return MODBUS_TIMEOUT;

  if (resp[1] & 0x80) {  // exception response: id, fc|0x80, code, crc
    uint16_t crc = crc16(resp, 3);
    if (resp[3] != (crc & 0xFF) || resp[4] != (crc >> 8)) return MODBUS_CRC_ERROR;
    _lastException = resp[2];
    return MODBUS_EXCEPTION;
  }
  if (gotLen < expectedLen) return MODBUS_TIMEOUT;

  uint16_t crc = crc16(resp, gotLen - 2);
  if (resp[gotLen - 2] != (crc & 0xFF) || resp[gotLen - 1] != (crc >> 8)) return MODBUS_CRC_ERROR;
  return MODBUS_OK;
}

ModbusStatus ModbusRTUMaster::transaction(const uint8_t *req, size_t reqLen,
                                          uint8_t *resp, size_t expectedLen,
                                          size_t &gotLen) {
  if (!_stream) return MODBUS_NOT_STARTED;
  if (!lock()) return MODBUS_BUSY;
  ModbusStatus st = MODBUS_TIMEOUT;
  for (uint8_t attempt = 0; attempt <= _retries; attempt++) {
    st = transactionOnce(req, reqLen, resp, expectedLen, gotLen);
    // An exception is a valid answer: retrying will not change it.
    if (st == MODBUS_OK || st == MODBUS_EXCEPTION) break;
  }
  unlock();
  return st;
}

ModbusStatus ModbusRTUMaster::readRegisters(uint8_t fc, uint8_t id, uint16_t addr,
                                            uint16_t qty, uint16_t *dst) {
  if (id == 0 || qty == 0 || qty > MAX_REGS || !dst) return MODBUS_INVALID_ARG;
  uint8_t req[8];
  req[0] = id;
  req[1] = fc;
  req[2] = addr >> 8;
  req[3] = addr & 0xFF;
  req[4] = qty >> 8;
  req[5] = qty & 0xFF;
  uint16_t crc = crc16(req, 6);
  req[6] = crc & 0xFF;
  req[7] = crc >> 8;

  uint8_t resp[5 + 2 * MAX_REGS];
  size_t got = 0;
  const size_t expected = 5 + 2 * qty;
  ModbusStatus st = transaction(req, sizeof(req), resp, expected, got);
  if (st != MODBUS_OK) return st;
  if (resp[2] != 2 * qty) return MODBUS_BAD_RESPONSE;
  for (uint16_t i = 0; i < qty; i++) {
    dst[i] = ((uint16_t)resp[3 + 2 * i] << 8) | resp[4 + 2 * i];
  }
  return MODBUS_OK;
}

ModbusStatus ModbusRTUMaster::readHoldingRegisters(uint8_t id, uint16_t addr, uint16_t qty, uint16_t *dst) {
  return readRegisters(0x03, id, addr, qty, dst);
}

ModbusStatus ModbusRTUMaster::readInputRegisters(uint8_t id, uint16_t addr, uint16_t qty, uint16_t *dst) {
  return readRegisters(0x04, id, addr, qty, dst);
}

ModbusStatus ModbusRTUMaster::writeSingleRegister(uint8_t id, uint16_t addr, uint16_t value) {
  uint8_t req[8];
  req[0] = id;
  req[1] = 0x06;
  req[2] = addr >> 8;
  req[3] = addr & 0xFF;
  req[4] = value >> 8;
  req[5] = value & 0xFF;
  uint16_t crc = crc16(req, 6);
  req[6] = crc & 0xFF;
  req[7] = crc >> 8;

  uint8_t resp[8];
  size_t got = 0;
  ModbusStatus st = transaction(req, sizeof(req), resp, sizeof(resp), got);
  if (st != MODBUS_OK || id == 0) return st;
  // Normal answer echoes address (and value) of the request.
  if (resp[2] != req[2] || resp[3] != req[3]) return MODBUS_BAD_RESPONSE;
  return MODBUS_OK;
}

ModbusStatus ModbusRTUMaster::writeMultipleRegisters(uint8_t id, uint16_t addr, uint16_t qty,
                                                     const uint16_t *src) {
  if (qty == 0 || qty > MAX_REGS || !src) return MODBUS_INVALID_ARG;
  uint8_t req[9 + 2 * MAX_REGS];
  req[0] = id;
  req[1] = 0x10;
  req[2] = addr >> 8;
  req[3] = addr & 0xFF;
  req[4] = qty >> 8;
  req[5] = qty & 0xFF;
  req[6] = 2 * qty;
  for (uint16_t i = 0; i < qty; i++) {
    req[7 + 2 * i] = src[i] >> 8;
    req[8 + 2 * i] = src[i] & 0xFF;
  }
  size_t len = 7 + 2 * qty;
  uint16_t crc = crc16(req, len);
  req[len++] = crc & 0xFF;
  req[len++] = crc >> 8;

  uint8_t resp[8];
  size_t got = 0;
  ModbusStatus st = transaction(req, len, resp, sizeof(resp), got);
  if (st != MODBUS_OK || id == 0) return st;
  if (resp[2] != req[2] || resp[3] != req[3] || resp[4] != req[4] || resp[5] != req[5])
    return MODBUS_BAD_RESPONSE;
  return MODBUS_OK;
}
