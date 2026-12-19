/*
 *   Copyright (C) 2026 by C31AG
 *
 *   This program is free software; you can redistribute it and/or modify
 *   it under the terms of the GNU General Public License as published by
 *   the Free Software Foundation; either version 2 of the License, or
 *   (at your option) any later version.
 *
 *   This program is distributed in the hope that it will be useful,
 *   but WITHOUT ANY WARRANTY; without even the implied warranty of
 *   MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 *   GNU General Public License for more details.
 */

// DMR single frequency repeater with one ADF7021. A direct mode call is
// received on its own timeslot and sent again, 90 ms later, on the other
// timeslot of the same frequency; the chip turns around twice per 60 ms.
// Every received bit is stamped with the CPU cycle counter, because the
// chip's bit clock starts over at each turnaround and counting bits would
// slip. Nothing is sent once the call has ended (no hang): direct mode
// radios key up in step with what they hear, on the same slot.

#if !defined(DMRSFR_H)
#define  DMRSFR_H

#include "DMRDefines.h"

// One ring entry per received bit: the time stamp, bit 0 replaced by the data
const uint16_t SFR_RING = 512U;
const uint8_t  SFR_QUEUE = 2U;
const uint8_t  SFR_PAST  = 8U;

// The ring. With two ADF7021 the duplex transmitter's queues are in it too.
extern uint32_t sfrMemory[SFR_RING];

class CDMRSFR {
public:
  CDMRSFR();

  void start();                       // the cycle counter
  void reset();                       // forget the call and what is queued

  bool isOn() const     { return m_on; }
  bool isBusy() const   { return m_state != SFR_NONE || m_armed || m_txOn || m_qLen > 0U; }
  bool isSending() const { return m_armed || m_txOn; }
  uint8_t getRamp() const { return m_ramp; }

  void setColorCode(uint8_t colorCode) { m_colorCode = colorCode; }

  bool clock(uint8_t clk);            // interrupt: true if this edge was ours
  void process();                     // main loop
  void host();                        // the host has sent something
  void checkHost();                   // main loop: off if it no longer does
  bool watch();                       // scanning another mode: is a DMR radio keying?

  uint8_t command(const uint8_t* data, uint8_t length);
  uint8_t status(uint8_t* reply) const;

private:
  enum SFR_STATE { SFR_NONE, SFR_VOICE, SFR_DATA };

  // Settings (command)
  volatile bool     m_on;
  bool     m_counter;                 // the cycle counter runs
  uint32_t m_hostAt;                  // the last command from the host

  // The clock, against the radio's
  uint32_t m_cycFrame;                // cycles in 60 ms
  uint8_t  m_calLevel;                // 0 nominal, 1 roughly, 2 measured
  uint32_t m_calAt;
  uint16_t m_calBits;
  volatile uint32_t m_calTxA, m_calTxB;
  void     calibrate(uint32_t cycles, bool exact);

  uint16_t freeStack() const;         // bytes of RAM never used
  uint16_t m_lead;                    // filler before the burst, us
  int16_t  m_trim;                    // moves the burst, us
  uint8_t  m_tail;                    // filler bits after the burst
  uint8_t  m_ramp;                    // register 2 PA ramp, 0-7

  uint8_t  m_outCC;                   // color code of the repeat, 255 the one received

  // Receive: written by the interrupt
  volatile uint32_t* const m_ring;
  volatile uint16_t m_head;

  // Receive: main loop
  uint16_t  m_tailPtr;
  uint64_t  m_pattern;
  uint8_t   m_run;                    // contiguous bits in the pattern
  uint32_t  m_last;
  SFR_STATE m_state;
  bool      m_pending;                // a burst is being received
  uint32_t  m_t0;                     // its first bit
  uint8_t   m_sync;                   // 0, CONTROL_VOICE or CONTROL_DATA
  uint16_t  m_rssi;
  uint8_t   m_n;
  uint8_t   m_lost;
  uint8_t   m_colorCode;
  uint8_t   m_frame[DMR_FRAME_LENGTH_BYTES + 3U];

  // To be sent, in order
  struct { uint32_t t; uint8_t data[DMR_FRAME_LENGTH_BYTES]; } m_q[SFR_QUEUE];
  uint8_t   m_qHead;
  uint8_t   m_qLen;

  // What has been repeated lately, to know it if another repeater sends it back
  struct { uint32_t t; uint8_t type; uint8_t data[8U]; } m_past[SFR_PAST];
  uint8_t   m_pastPtr;
  uint8_t   m_lcss;                   // of the last EMB
  uint8_t   m_same;                   // bursts in a row that looked like an echo, and weren't voice

  // Transmit: shared with the interrupt
  uint8_t           m_tx[DMR_FRAME_LENGTH_BYTES];
  volatile bool     m_armed;
  volatile bool     m_txOn;
  volatile bool     m_rxLoaded;       // register 0 for RX is in the chip, waiting for its strobe
  volatile uint16_t m_bits;           // sent since the carrier came on
  volatile int16_t  m_pos;            // in the burst, -1 before it
  volatile uint32_t m_onAt;
  volatile uint32_t m_payAt;
  volatile uint32_t m_started;        // when the first payload bit went out
  volatile uint32_t m_strobe;
  volatile uint16_t m_edge[8U];       // first clock edges after the strobe, us
  bool              m_wasOn;

  // Scan: the power going on and off every 60 ms
  uint32_t m_wLast;
  uint32_t m_wEdge;
  uint32_t m_wJump;
  int16_t  m_wLevel;                  // smoothed level, -dBm x 16
  uint16_t m_wFloor;                  // the weakest
  uint8_t  m_wDecay;
  uint8_t  m_wSame;
  bool     m_wUp;
  bool     m_wShape;                  // the last pulse was as long as a burst
  bool     m_wHold;

  // Counters (status)
  uint16_t m_cRx, m_cTx, m_cLate, m_cBad, m_cCalls, m_cSync, m_cJump, m_cEcho;
  int16_t  m_error;                   // last sync against the 60 ms grid, us
  uint8_t  m_minBits;                 // fewest bits seen in a burst, less 200

  uint8_t nextBit(uint32_t now);
  void    receive();
  void    finish();
  void    transmit();
  void    queue(uint8_t type);
  bool    echo(uint8_t type);
  void    lost();
  void    skip();
  bool    emb();
  uint8_t outCC() const { return m_outCC < 16U ? m_outCC : m_colorCode; }
  void    putSync();
};

#endif
