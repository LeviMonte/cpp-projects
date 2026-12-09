/*
  ModbusResponder: a small Modbus TCP server for Arduino.

  It only answers Read Holding Registers (function code 3). Your sketch
  owns the register array and keeps it updated; this just handles the
  Modbus framing and sends the reply. I followed the spec on modbus.org.

  Buffer size: #define MODBUS_MAX_REGS before you include this file
  (for example 2 for a two-channel sensor). If you don't, it defaults
  to 125, the most function code 3 allows, which wastes RAM.

      #define MODBUS_MAX_REGS 2
      #include <ModbusResponder.h>

  Why there's no .cpp file: a #define in your sketch can't reach code
  that's compiled separately in a .cpp. Keeping serve() in the header
  means the buffer gets sized by whatever MODBUS_MAX_REGS you set.
  If you split it into a .cpp, that stops working.

  Copyright (c) 2026 Levi Monte
  SPDX-License-Identifier: Apache-2.0
*/

#ifndef MODBUS_RESPONDER_H
#define MODBUS_RESPONDER_H

#include <Arduino.h>
#include <Client.h>

#ifndef MODBUS_MAX_REGS
#define MODBUS_MAX_REGS 125
#endif

class ModbusResponder {
  public:
    // regs:        your holding register array (you fill it in)
    // regCount:    how many registers are in it (capped at MODBUS_MAX_REGS)
    // regBaseAddr: the Modbus address that regs[0] maps to
    ModbusResponder(uint16_t* regs, uint16_t regCount, uint16_t regBaseAddr)
      : _regs(regs),
        _regCount(regCount > MODBUS_MAX_REGS ? MODBUS_MAX_REGS : regCount),
        _regBaseAddr(regBaseAddr)
    {
      // regCount gets capped above so that if someone adds a channel but
      // forgets to raise MODBUS_MAX_REGS, serve() can't write past its buffer.
    }

    // Call this once per loop when the client has data waiting.
    // Returns false if you should close the connection.
    bool serve(Client& client) {
      uint8_t buf[9 + 2 * MODBUS_MAX_REGS]; // sized by MODBUS_MAX_REGS from your sketch

      // MBAP header is 7 bytes
      if (client.readBytes(buf, 7) != 7) return false;

      uint16_t protoId = ((uint16_t)buf[2] << 8) | buf[3];
      uint16_t length  = ((uint16_t)buf[4] << 8) | buf[5];
      if (protoId != 0 || length < 2 || length > 255) return false;

      // Read the rest of the request (length counts the unit ID byte we already read)
      uint8_t pduLen = length - 1;
      const uint8_t maxPduCapacity = sizeof(buf) - 7; // never read more than the buffer holds
      uint8_t toRead = pduLen > maxPduCapacity ? maxPduCapacity : pduLen;

      if (client.readBytes(buf + 7, toRead) != toRead) return false;
      for (uint8_t i = toRead; i < pduLen; i++) {
        if (client.read() < 0) return false; // throw away extra bytes so the next request lines up
      }

      uint8_t fc = buf[7];
      uint8_t pduLenResp; // function code + data, not counting the unit ID

      if (fc == 0x03 && pduLen == 5) {
        uint16_t addr = ((uint16_t)buf[8] << 8) | buf[9];
        uint16_t qty  = ((uint16_t)buf[10] << 8) | buf[11];

        if (qty == 0 || addr < _regBaseAddr ||
            (uint32_t)addr + qty > (uint32_t)_regBaseAddr + _regCount) {
          buf[7] = fc | 0x80;
          buf[8] = 0x02; // error 2: illegal data address
          pduLenResp = 2;
        } else {
          buf[8] = qty * 2;
          uint8_t p = 9;
          for (uint16_t i = 0; i < qty; i++) {
            uint16_t v = _regs[addr - _regBaseAddr + i];
            buf[p++] = v >> 8;
            buf[p++] = v & 0xFF;
          }
          pduLenResp = 2 + qty * 2;
        }
      } else {
        buf[7] = fc | 0x80;
        buf[8] = 0x01; // error 1: illegal function
        pduLenResp = 2;
      }

      // Fix up the length field in the header and send the reply
      uint16_t mbapLength = pduLenResp + 1; // +1 for the unit ID
      buf[4] = mbapLength >> 8;
      buf[5] = mbapLength & 0xFF;

      client.write(buf, 7 + pduLenResp); // 7-byte header + response
      return true;
    }

  private:
    uint16_t* _regs;
    uint16_t  _regCount;
    uint16_t  _regBaseAddr;
};

#endif // MODBUS_RESPONDER_H
