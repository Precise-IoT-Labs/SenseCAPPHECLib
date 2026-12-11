/*
 * ReadPhEc.ino
 * Reads a SenseCAP S-pH-01 (Modbus address 2) and a SenseCAP S-EC-01
 * (Modbus address 3) sharing the RS485 bus of a Waveshare ESP32-S3-Relay-6CH.
 *
 * Wiring (both sensors in parallel on the board's RS485 terminal):
 *   Sensor Yellow (T+ / A)  -> RS485 A+
 *   Sensor White  (T- / B)  -> RS485 B-
 *   Sensor Red    (V+)      -> +5..24 V DC  (3.9-30 V accepted)
 *   Sensor Black  (GND)     -> supply GND
 * Fit the board's 120R termination jumper if the cable is long.
 *
 * Arduino IDE: board "ESP32S3 Dev Module". Serial Monitor at 115200.
 */
#include <SenseCAPPHECLib.h>

ModbusRTUMaster bus;
SensorPH phSensor(bus, 2);   // pH sensor at Modbus node 2
SensorEC ecSensor(bus, 3);   // EC sensor at Modbus node 3

const uint32_t READ_INTERVAL_MS = 2000;

void setup() {
  Serial.begin(115200);
  delay(1500);
  Serial.println("\nSenseCAP pH + EC over RS485 (ESP32-S3-Relay-6CH)");

  // UART1 on GPIO18 (RX) / GPIO17 (TX), 9600 bps 8N1 = sensor defaults.
  bus.begin(Serial1, 9600, WS_RS485_RX_PIN, WS_RS485_TX_PIN);
  bus.setTimeout(300);
  bus.setRetries(2);
  // bus.setDebug(&Serial);   // uncomment to print every Modbus frame

  delay(2000);  // sensors need < 2 s to start up

  Serial.printf("pH sensor (node %u): %s\n", phSensor.address(),
                phSensor.isConnected() ? "found" : phSensor.lastError());
  Serial.printf("EC sensor (node %u): %s\n", ecSensor.address(),
                ecSensor.isConnected() ? "found" : ecSensor.lastError());
}

void loop() {
  static uint32_t last = 0;
  if (millis() - last < READ_INTERVAL_MS) return;
  last = millis();

  if (phSensor.read()) {
    Serial.printf("pH: %.2f   pH-probe temp: %.2f C\n",
                  phSensor.pH(), phSensor.temperature());
  } else {
    Serial.printf("pH read failed: %s\n", phSensor.lastError());
  }

  if (ecSensor.read()) {
    Serial.printf("EC: %u uS/cm (%.3f mS/cm)   TDS: %u mg/L   Salinity: %u mg/L   Temp: %.2f C\n",
                  (unsigned)ecSensor.ec(), ecSensor.ec_mScm(), (unsigned)ecSensor.tds(),
                  (unsigned)ecSensor.salinity(), ecSensor.temperature());
  } else {
    Serial.printf("EC read failed: %s\n", ecSensor.lastError());
  }
  Serial.println();
}
