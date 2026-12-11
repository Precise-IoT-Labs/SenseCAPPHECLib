/*
 * Calibrate.ino
 * Interactive calibration of the SenseCAP pH (node 2) and EC (node 3)
 * sensors through the Serial Monitor (115200, "Newline").
 *
 * pH : rinse the electrode, immerse it in the buffer, wait until the live
 *      reading is stable, then send the command for that buffer.
 *      Do 7.00 first, then 4.01 and/or 10.01.
 * EC : use standard solutions at ~25 degC, wait for temperature and EC to
 *      settle, then send the command.
 *
 * Commands:
 *   p4  -> calibrate pH 4.01        e1 -> calibrate EC 1413 uS/cm
 *   p7  -> calibrate pH 7.00        e2 -> calibrate EC 12880 uS/cm
 *   p10 -> calibrate pH 10.01       i  -> show calibration registers
 *   l   -> toggle live readings (on by default)
 */
#include <SenseCAPPHECLib.h>

ModbusRTUMaster bus;
SensorPH phSensor(bus, 2);
SensorEC ecSensor(bus, 3);
bool live = true;

void report(const char *what, ModbusStatus st) {
  Serial.printf(">> %s: %s\n", what, st == MODBUS_OK ? "done" : modbusStatusToString(st));
}

void showInfo() {
  for (uint8_t p = PH_CAL_4_01; p <= PH_CAL_10_01; p++) {
    int16_t v;
    if (phSensor.readCalibrationAD((PhCalPoint)p, v) == MODBUS_OK)
      Serial.printf("pH cal AD[%u] = %d\n", p, v);
  }
  uint16_t c1, c2;
  if (ecSensor.readCalibrationValue(EC_CAL_1413, c1) == MODBUS_OK &&
      ecSensor.readCalibrationValue(EC_CAL_12880, c2) == MODBUS_OK)
    Serial.printf("EC cal 1413 = %u, 12880 = %u\n", c1, c2);
  float k;
  if (ecSensor.getElectrodeConstant(k) == MODBUS_OK) Serial.printf("EC cell constant = %.3f\n", k);
  if (ecSensor.getECTempCoefficient(k) == MODBUS_OK) Serial.printf("EC temp coef = %.1f %%/C\n", k);
}

void setup() {
  Serial.begin(115200);
  delay(1500);
  bus.begin(Serial1, 9600, WS_RS485_RX_PIN, WS_RS485_TX_PIN);
  delay(2000);
  Serial.println("Calibration tool. Commands: p4 p7 p10 e1 e2 i l");
  showInfo();
}

void loop() {
  if (Serial.available()) {
    String cmd = Serial.readStringUntil('\n');
    cmd.trim();
    cmd.toLowerCase();
    if (cmd == "p4")       report("pH 4.01", phSensor.calibrate(PH_CAL_4_01));
    else if (cmd == "p7")  report("pH 7.00", phSensor.calibrate(PH_CAL_7_00));
    else if (cmd == "p10") report("pH 10.01", phSensor.calibrate(PH_CAL_10_01));
    else if (cmd == "e1")  report("EC 1413", ecSensor.calibrate(EC_CAL_1413));
    else if (cmd == "e2")  report("EC 12880", ecSensor.calibrate(EC_CAL_12880));
    else if (cmd == "i")   showInfo();
    else if (cmd == "l")   live = !live;
    else if (cmd.length()) Serial.println("Unknown command.");
  }

  static uint32_t last = 0;
  if (live && millis() - last > 1000) {
    last = millis();
    bool okPh = phSensor.read();
    bool okEc = ecSensor.read();
    Serial.printf("pH %s | EC %s\n",
                  okPh ? String(phSensor.pH(), 2).c_str() : "--",
                  okEc ? (String(ecSensor.ec()) + " uS/cm @ " + String(ecSensor.temperature(), 1) + " C").c_str() : "--");
  }
}
