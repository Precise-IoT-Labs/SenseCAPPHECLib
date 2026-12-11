/*
 * SenseCAPPHECLib.h
 * Copyright (c) 2026 Jesús Bejarano Quesada (preciseiot.com)
 * SPDX-License-Identifier: MIT
 * Arduino library for SenseCAP S-pH-01 (pH) and S-EC-01 (EC/TDS) sensors
 * over RS485 Modbus RTU on the Waveshare ESP32-S3-Relay-6CH.
 *
 * Quick start:
 *   ModbusRTUMaster bus;
 *   SensorPH ph(bus, 2);
 *   SensorEC ec(bus, 3);
 *   bus.begin(Serial1);          // 9600 8N1 on GPIO18 (RX) / GPIO17 (TX)
 *   if (ph.read()) Serial.println(ph.pH());
 *   if (ec.read()) Serial.println(ec.ec());
 */
#pragma once

#include "ModbusRTUMaster.h"
#include "SenseCapSensor.h"
#include "SensorPH.h"
#include "SensorEC.h"
