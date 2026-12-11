/*
 * SetSensorAddress.ino
 * One-time setup tool: both SenseCAP sensors ship with Modbus address 1,
 * so each one must be given its own address BEFORE they share the bus.
 *
 * Procedure (repeat for each sensor):
 *   1. Connect ONLY ONE sensor to the RS485 terminal.
 *   2. Open the Serial Monitor (115200, "Newline").
 *   3. The sketch scans addresses 1..247 and shows where the sensor answers.
 *   4. Type the new address:  2 for the pH sensor, 3 for the EC sensor.
 *   5. Power-cycle the SENSOR (the new address applies after re-power),
 *      then type  s  to rescan and confirm.
 */
#include <SenseCAPPHECLib.h>

ModbusRTUMaster bus;
SenseCapSensor sensor(bus, 1);
int foundAddr = -1;

void scan() {
  Serial.println("Scanning addresses 1..247 ...");
  bus.setRetries(0);
  bus.setTimeout(60);
  foundAddr = -1;
  for (int a = 1; a <= 247; a++) {
    sensor.setAddress(a);
    if (sensor.isConnected()) {
      foundAddr = a;
      Serial.printf("  sensor answers at address %d\n", a);
      break;
    }
  }
  bus.setRetries(2);
  bus.setTimeout(300);
  if (foundAddr < 0) {
    Serial.println("  no sensor found (check wiring, power, A/B polarity, 9600 bps).");
    return;
  }
  SenseCapCommConfig c;
  if (sensor.readCommConfig(c) == MODBUS_OK) {
    Serial.printf("  baud=%lu parity=%u stopbits=%u respDelay=%u ms activeOutput=%u s\n",
                  (unsigned long)senseCapBaudToBps(c.baudCode), (unsigned)c.parity,
                  (unsigned)c.stopBits + 1, (unsigned)c.responseDelay10ms * 10,
                  (unsigned)c.activeOutputSec);
    // Hint only: ELECTRODECONSTANT (0x0025, 500..1500) exists on the S-EC-01.
    uint16_t k = 0;
    bool isEc = sensor.readHolding(SensorEC::REG_ELECTRODE_CONST, &k, 1) == MODBUS_OK &&
                k >= 500 && k <= 1500;
    Serial.printf("  probably the %s sensor\n", isEc ? "EC" : "pH");
  }
  Serial.println("Type the new address (e.g. 2 = pH, 3 = EC) or 's' to rescan.");
}

void setup() {
  Serial.begin(115200);
  delay(1500);
  bus.begin(Serial1, 9600, WS_RS485_RX_PIN, WS_RS485_TX_PIN);
  delay(2000);
  scan();
}

void loop() {
  if (!Serial.available()) return;
  String line = Serial.readStringUntil('\n');
  line.trim();
  if (line.length() == 0) return;

  if (line == "s" || line == "S") { scan(); return; }

  int newAddr = line.toInt();
  if (foundAddr < 0) { Serial.println("No sensor found yet; type 's' to scan."); return; }
  if (newAddr < 1 || newAddr > 247) { Serial.println("Address must be 1..247."); return; }

  sensor.setAddress(foundAddr);
  ModbusStatus st = sensor.setSlaveAddress(newAddr);
  if (st == MODBUS_OK) {
    Serial.printf("Address %d -> %d written. Power-cycle the sensor, then type 's'.\n",
                  foundAddr, newAddr);
  } else {
    Serial.printf("Write failed: %s\n", modbusStatusToString(st));
  }
}
