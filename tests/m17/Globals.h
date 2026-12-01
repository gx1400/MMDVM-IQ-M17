/*
 *   Test stub for the M17 loopback test. Replaces the application Globals.h so
 *   that M17RX.cpp and M17TX.cpp can be built without the SDR, UDP and MQTT
 *   layers. See tests/m17/run.sh.
 *
 *   This program is free software; you can redistribute it and/or modify
 *   it under the terms of the GNU General Public License as published by
 *   the Free Software Foundation; either version 2 of the License, or
 *   (at your option) any later version.
 */

#if !defined(GLOBALS_H)
#define  GLOBALS_H

#include <cstdint>
#include <vector>

#include "arm_math_rpi.h"

enum class MMDVM_STATE : uint8_t {
  IDLE   = 0U,
  DSTAR  = 1U,
  DMR    = 2U,
  YSF    = 3U,
  P25    = 4U,
  NXDN   = 5U,
  POCSAG = 6U,
  M17    = 7U,
  FM     = 10U,
  CWID   = 97U
};

#include "Log.h"
#include "M17RX.h"
#include "M17TX.h"

const uint16_t TX_BUFFER_LEN = 4000U;

extern bool m_duplex;
extern bool m_tx;

struct CapturedFrame {
  uint8_t              type;      // 0x45 LSF, 0x46 stream, 0x47 packet, 0x48 lost, 0x49 EOT
  std::vector<uint8_t> data;
};

class CSerialPort {
public:
  std::vector<CapturedFrame> m_frames;

  void writeM17LinkSetup(const uint8_t* data, uint8_t length) { m_frames.push_back({0x45U, std::vector<uint8_t>(data, data + length)}); }
  void writeM17Stream(const uint8_t* data, uint8_t length)    { m_frames.push_back({0x46U, std::vector<uint8_t>(data, data + length)}); }
  void writeM17Packet(const uint8_t* data, uint8_t length)    { m_frames.push_back({0x47U, std::vector<uint8_t>(data, data + length)}); }
  void writeM17EOT()                                          { m_frames.push_back({0x49U, {}}); }
  void writeM17Lost()                                         { m_frames.push_back({0x48U, {}}); }
};

class CIO {
public:
  std::vector<q15_t> m_txSamples;

  uint16_t getSpace() const { return 200U; }

  void write(MMDVM_STATE, const q15_t* samples, uint16_t length, const uint8_t* = nullptr)
  {
    m_tx = true;
    m_txSamples.insert(m_txSamples.end(), samples, samples + length);
  }
};

extern CSerialPort serial;
extern CIO io;

#endif
