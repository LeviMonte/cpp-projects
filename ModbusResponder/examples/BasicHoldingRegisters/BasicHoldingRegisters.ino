#include <SPI.h>
#include <Ethernet.h>

#define MODBUS_MAX_REGS 2
#include <ModbusResponder.h>

byte mac[] = { 0xDE, 0xAD, 0xBE, 0xEF, 0xFE, 0xED };
IPAddress staticIP(192, 168, 0, 177);
const uint16_t MODBUS_PORT = 502;

EthernetServer ethServer(MODBUS_PORT);

uint16_t holdingRegs[MODBUS_MAX_REGS] = { 0 };
ModbusResponder responder(holdingRegs, MODBUS_MAX_REGS,  0);

void updateRegisters() {
  holdingRegs[0]++;
  holdingRegs[1] = millis() / 1000;
}

void setup() {
  Ethernet.init(10);
  Ethernet.begin(mac, staticIP);
  ethServer.begin();
}

void loop() {
  updateRegisters();

  EthernetClient client = ethServer.available();
  if (client) {
    while (client.connected()) {
      updateRegisters();
      if (client.available()) {
        if (!responder.serve(client)) {
          client.stop();
          break;
        }
      }
    }
  }

  delay(50);
}
