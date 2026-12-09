/*
  Pressure reader using ModbusResponder.
  This is the setup I used for my Jefferson Lab (SRGS) cryogenics project.

  Reads 4-20 mA signals from two 24 V pressure transducers. Each loop runs
  through a 250 ohm shunt, the ADC reads the voltage across it, and the
  current (in hundredths of a mA) gets served to the PLC over Modbus TCP.
*/
#include <SPI.h>
#include <Ethernet.h>
#include "constants.h"

// MODBUS_MAX_REGS has to be set before the #include. Setting it from
// NUM_HOLDING_REGS means there's only one number to change if you add channels.
#define MODBUS_MAX_REGS NUM_HOLDING_REGS
#include <ModbusResponder.h>

#define DEBUG_SERIAL 0
#define USE_STATIC_IP 1

#if USE_STATIC_IP
IPAddress staticIP(192, 168, 0, 177); // change to match your PLC's subnet
#endif

EthernetServer ethServer(MODBUS_PORT);

uint16_t holdingRegs[NUM_HOLDING_REGS] = { 0 };
ModbusResponder responder(holdingRegs, NUM_HOLDING_REGS, HOLDING_REG_ADDR);

// Channels: set NUM_CHANNELS and list one analog pin per channel.
// Everything below loops over NUM_CHANNELS, so this is the only place to
// change (plus NUM_HOLDING_REGS in constants.h).
const uint8_t NUM_CHANNELS = 2;
const uint8_t ANALOG_PINS[NUM_CHANNELS] = { PRESSURE_PIN, DP_PIN };

const uint8_t NUM_SAMPLES = 8;
uint16_t samples[NUM_CHANNELS][NUM_SAMPLES];
uint16_t sampleSum[NUM_CHANNELS];
uint8_t  sampleIndex[NUM_CHANNELS];
uint8_t  sampleCount[NUM_CHANNELS];

void setup() {
#if DEBUG_SERIAL
  Serial.begin(9600);
#endif
  for (uint8_t ch = 0; ch < NUM_CHANNELS; ch++) {
    for (uint8_t i = 0; i < NUM_SAMPLES; i++) samples[ch][i] = 0;
    sampleSum[ch]   = 0;
    sampleIndex[ch] = 0;
    sampleCount[ch] = 0;
  }

  Ethernet.init(10);
#if USE_STATIC_IP
  Ethernet.begin(mac, staticIP);
#else
  Ethernet.begin(mac);
#endif
  ethServer.begin();

#if DEBUG_SERIAL
  Serial.print(F("Modbus TCP server running at "));
  Serial.println(Ethernet.localIP());
#endif
}

// Moving average: updates the running sum for one channel and returns the average
uint16_t readFilteredRaw(uint8_t ch) {
  uint16_t raw = analogRead(ANALOG_PINS[ch]);
  sampleSum[ch] -= samples[ch][sampleIndex[ch]];
  samples[ch][sampleIndex[ch]] = raw;
  sampleSum[ch] += raw;
  if (++sampleIndex[ch] >= NUM_SAMPLES) sampleIndex[ch] = 0;
  if (sampleCount[ch] < NUM_SAMPLES) sampleCount[ch]++;
  return sampleSum[ch] / sampleCount[ch];
}

void updateHoldingRegisters() {
  for (uint8_t ch = 0; ch < NUM_CHANNELS; ch++) {
    uint16_t avgRaw = readFilteredRaw(ch);
    // Assumes every channel uses the same shunt and reference voltage.
    // If yours don't, make these per-channel arrays like ANALOG_PINS.
    uint32_t centiMA = ((uint32_t)avgRaw * VREF_MV * 100UL) / ((uint32_t)ADC_MAX * SHUNT_OHMS);
    holdingRegs[ch] = constrain((uint16_t)centiMA, CURRENT_MIN_MA * 100, CURRENT_MAX_MA * 100);
#if DEBUG_SERIAL
    uint16_t whole = holdingRegs[ch] / 100;
    uint16_t frac = holdingRegs[ch] % 100;
    Serial.print(F("Channel "));
    Serial.print(ch);
    Serial.print(F(": "));
    Serial.print(whole);
    Serial.print(F("."));
    if (frac < 10) Serial.print('0');
    Serial.print(frac);
    Serial.println(F(" mA"));
#endif
  }
}

void loop() {
  updateHoldingRegisters();
  EthernetClient client = ethServer.available();
  if (client) {
#if DEBUG_SERIAL
    Serial.println(F("Client connected"));
#endif
    while (client.connected()) {
      updateHoldingRegisters();
      if (client.available()) {
        if (!responder.serve(client)) {
          client.stop();
          break;
        }
      }
    }
#if DEBUG_SERIAL
    Serial.println(F("Client disconnected"));
#endif
  }
  delay(50);
}
