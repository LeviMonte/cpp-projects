/*
  BasicHoldingRegisters: the simplest ModbusResponder example.

  Serves two holding registers over Modbus TCP. The values are just a
  counter and the seconds since boot so you can see them change from the
  PLC side. In a real sketch you'd put sensor readings in holdingRegs[].

  Hardware: an Arduino with a W5x00 Ethernet shield. Any board with an
  Arduino Client (Ethernet or WiFi) should work.

  Register map (base address 0):
    holdingRegs[0] = Modbus address 0
    holdingRegs[1] = Modbus address 1
*/

#include <SPI.h>
#include <Ethernet.h>

// Set this before the #include (see the README)
#define MODBUS_MAX_REGS 2
#include <ModbusResponder.h>

byte mac[] = { 0xDE, 0xAD, 0xBE, 0xEF, 0xFE, 0xED }; // unique per device on your subnet
IPAddress staticIP(192, 168, 0, 177);               // match your PLC's subnet
const uint16_t MODBUS_PORT = 502;                   // standard Modbus TCP port

EthernetServer ethServer(MODBUS_PORT);

uint16_t holdingRegs[MODBUS_MAX_REGS] = { 0 };
ModbusResponder responder(holdingRegs, MODBUS_MAX_REGS, /* baseAddr */ 0);

void updateRegisters() {
  // Swap this out for your own readings (analogRead, a sensor library, etc.)
  holdingRegs[0]++;               // counter, just so you can see it update
  holdingRegs[1] = millis() / 1000; // seconds since boot
}

void setup() {
  Ethernet.init(10);              // CS pin for most W5x00 shields
  Ethernet.begin(mac, staticIP);
  ethServer.begin();
}

void loop() {
  updateRegisters();

  EthernetClient client = ethServer.available();
  if (client) {
    while (client.connected()) {
      updateRegisters();          // keep values updated while the PLC is polling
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
