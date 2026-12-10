#ifndef CONSTANTS_H
#define CONSTANTS_H
#include <Arduino.h>

const uint8_t PRESSURE_PIN = A0;
const uint8_t DP_PIN       = A1;

const uint16_t SHUNT_OHMS     = 250;
const uint16_t VREF_MV        = 5000;
const uint16_t ADC_MAX        = 1023;
const uint16_t CURRENT_MIN_MA = 4;
const uint16_t CURRENT_MAX_MA = 20;

byte mac[] = { 0xDE, 0xAD, 0xBE, 0xEF, 0xFE, 0xED };
const uint16_t MODBUS_PORT = 502;

const uint16_t HOLDING_REG_ADDR = 0x00;
const uint16_t NUM_HOLDING_REGS = 2;

#endif
