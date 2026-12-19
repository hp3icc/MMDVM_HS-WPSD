/*
 *   Copyright (C) 2026 by C31AG
 *   Frame handling after DMRDMORX.cpp, Copyright (C) 2009-2016 by Jonathan
 *   Naylor G4KLX and (C) 2016,2017,2018 by Andy Uribe CA6JAU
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

#include "Config.h"

#if defined(DMR_SFR)

#if !defined(SEND_RSSI_DATA)
#error "DMR_SFR needs SEND_RSSI_DATA"
#endif

#include "Globals.h"
#include "ADF7021.h"
#include "DMRSFR.h"
#include "DMRSlotType.h"
#include "Utils.h"

extern volatile uint32_t AD7021_control_word;
extern uint32_t ADF7021_RX_REG0;
extern uint32_t ADF7021_TX_REG0;

#if !defined(SFR_CYCLES)
#define SFR_CYCLES  (*(volatile uint32_t*)0xE0001004)
#define SFR_DWTCTRL (*(volatile uint32_t*)0xE0001000)
#define SFR_DEMCR   (*(volatile uint32_t*)0xE000EDFC)
#endif

const uint32_t CYC_US     = 72U;
const uint32_t CYC_BIT    = 7500U;              // 9600 bit/s
const uint32_t CYC_FRAME  = 60000U * CYC_US;    // nominal, see calibrate()
const uint16_t CAL_BITS   = 2048U;

// A bit reaches the air this long after the chip has taken it (4FSK with the
// raised cosine filter, measured): data goes in early, and the carrier stays on
// for as long after the last bit (m_tail)
const uint32_t TX_LATENCY = 1710U * CYC_US;

const uint16_t BURST_BITS = 264U;
const uint16_t SYNC_LAST  = 155U;               // the sync's last bit in the burst

const uint8_t CTRL_VOICE  = 0x20U;
const uint8_t CTRL_DATA   = 0x40U;

const uint8_t SYNC_ERRS_IDLE = 3U;
const uint8_t SYNC_ERRS_CALL = 5U;
const uint8_t MAX_LOST    = 8U;                 // bursts without a sign of the call

const uint8_t BITS[] = {0x80U, 0x40U, 0x20U, 0x10U, 0x08U, 0x04U, 0x02U, 0x01U};

static inline bool getBit(const uint8_t* p, uint16_t i) { return (p[i >> 3] & BITS[i & 7U]) != 0U; }
static inline void setBit(uint8_t* p, uint16_t i, bool b)
{
  if (b)
    p[i >> 3] |= BITS[i & 7U];
  else
    p[i >> 3] &= ~BITS[i & 7U];
}

uint32_t sfrMemory[SFR_RING];

CDMRSFR::CDMRSFR() :
m_on(false),
m_counter(false),
m_hostAt(0U),
m_cycFrame(CYC_FRAME),
m_calLevel(0U),
m_calAt(0U),
m_calBits(0U),
m_calTxA(0U),
m_calTxB(0U),
m_lead(200U),
m_trim(0),
m_tail(18U),
m_ramp(4U),
m_outCC(255U),
m_ring(sfrMemory),
m_head(0U),
m_tailPtr(0U),
m_pattern(0U),
m_run(0U),
m_last(0U),
m_state(SFR_NONE),
m_pending(false),
m_t0(0U),
m_sync(0U),
m_rssi(0U),
m_n(0U),
m_lost(0U),
m_colorCode(0U),
m_frame(),
m_q(),
m_qHead(0U),
m_qLen(0U),
m_past(),
m_pastPtr(0U),
m_lcss(0U),
m_same(0U),
m_tx(),
m_armed(false),
m_txOn(false),
m_rxLoaded(false),
m_bits(0U),
m_pos(-1),
m_onAt(0U),
m_payAt(0U),
m_started(0U),
m_wasOn(false),
m_wLast(0U), m_wEdge(0U), m_wJump(0U), m_wLevel(0), m_wFloor(0U), m_wDecay(0U), m_wSame(0U), m_wUp(false), m_wShape(false), m_wHold(false),
m_cRx(0U), m_cTx(0U), m_cLate(0U), m_cBad(0U), m_cCalls(0U), m_cSync(0U), m_cJump(0U), m_cEcho(0U),
m_error(0),
m_minBits(255U)
{
}

#if defined(SFR_DEMCR)
extern "C" void* _sbrk(int);
const uint32_t STACK_MARK = 0x5F52A053U;
#endif

// What lies between the heap and the stack was marked at the start
uint16_t CDMRSFR::freeStack() const
{
#if defined(SFR_DEMCR)
  const uint32_t* p = (const uint32_t*)((uint32_t(_sbrk(0)) + 3U) & ~3U);
  uint16_t n = 0U;
  while (n < 16384U && p[n / 4U] == STACK_MARK)
    n += 4U;
  return n;
#else
  return 0U;
#endif
}

void CDMRSFR::start()
{
#if defined(SFR_DEMCR)
  volatile uint32_t here = 0U;
  for (uint32_t* p = (uint32_t*)((uint32_t(_sbrk(0)) + 3U) & ~3U); p < (uint32_t*)&here - 16; p++)
    *p = STACK_MARK;
#endif

#if defined(SFR_DEMCR)
  SFR_DEMCR   |= 0x01000000U;                   // TRCENA
  SFR_DWTCTRL |= 1U;                            // CYCCNTENA
#endif

  // Some chips sold as STM32F103 may lack the counter: no repeater then
  uint32_t t = SFR_CYCLES;
  io.delay_us(100U);
  t = SFR_CYCLES - t;
  m_counter = t > 3600U && t < 14400U;
}

void CDMRSFR::reset()
{
  m_state   = SFR_NONE;
  m_pending = false;
  m_run     = 0U;
  m_tailPtr = m_head;
  m_qLen    = 0U;
  m_armed   = false;                            // a burst on air ends by itself
}

// ---- Interrupt ------------------------------------------------------------

uint8_t CDMRSFR::nextBit(uint32_t now)
{
  // 4FSK symbols are two bits from the moment the carrier came on, so the
  // burst can only start on an even bit: the nearest one to its time
  if (m_pos < 0 && (m_bits & 1U) == 0U && int32_t(now - m_payAt) >= -int32_t(CYC_BIT)) {
    m_pos     = 0;
    m_started = now;
  }

  if (m_pos >= 0 && m_pos < int16_t(BURST_BITS)) {
    uint8_t bit = getBit(m_tx, uint16_t(m_pos)) ? 1U : 0U;
    m_pos++;
    return bit;
  }

  if (m_pos >= 0)
    m_pos++;

  // Filler: +3 +3 -3 -3
  return (m_bits & 4U) ? 1U : ((m_bits & 1U) ? 1U : 0U);
}

static inline void dataPin(bool bit)
{
#if defined(BIDIR_DATA_PIN)
  io.RXD_pin_write(bit);
#else
  io.TXD_pin(bit);
#endif
}

static inline void strobe()
{
  io.SLE_pin(HIGH);
  asm volatile("nop \n\t nop \n\t nop \n\t");
  io.SLE_pin(LOW);
  io.SDATA_pin(LOW);
}

bool CDMRSFR::clock(uint8_t clk)
{
  if (!m_on || m_modemState_prev != STATE_DMR || m_calState != STATE_IDLE || m_duplex)
    return false;
  if (::m_tx && !m_txOn)                        // the host's own transmission
    return false;

  uint32_t now = SFR_CYCLES;

  if (!m_txOn) {
    if (clk == 1U) {
      m_ring[m_head] = (now & ~1U) | (io.RXD_pin() ? 1U : 0U);
      m_head = (m_head + 1U) & (SFR_RING - 1U);
    }
    // The carrier on at its exact time, whatever the received bit clock does:
    // at most half a bit of waiting here
    if (m_armed && int32_t(m_onAt - now) < int32_t(CYC_BIT / 2U + 400U)) {
#if defined(BIDIR_DATA_PIN)
      io.Data_dir_out(true);
#endif
      m_bits = 0U;
      m_pos  = -1;
      dataPin(nextBit(now));
      m_bits = 1U;
      for (uint16_t i = 0U; i < 1000U && int32_t(SFR_CYCLES - m_onAt) < 0; i++)
        ;
      strobe();
      m_strobe = SFR_CYCLES;
      m_armed  = false;
      m_txOn   = true;
      ::m_tx   = true;
    }
    return true;
  }

  if (m_bits <= 4U) {
    uint16_t d = uint16_t((now - m_strobe) / CYC_US);
    uint8_t  i = (m_bits - 1U) * 2U + (clk ? 1U : 0U);
    if (i < 8U)
      m_edge[i] = d;
  }

  if (clk == 0U) {
    if (m_rxLoaded && (m_bits & 1U) == 0U && m_pos >= int16_t(BURST_BITS + m_tail)) {
      // Back to receive: a quarter bit into a symbol that isn't sent
      dataPin(false);
      io.delay_us(26U);
      strobe();
#if defined(BIDIR_DATA_PIN)
      io.Data_dir_out(false);
#endif
      m_rxLoaded = false;
      m_txOn     = false;
      ::m_tx     = false;
    } else {
      dataPin(nextBit(now));
      m_bits++;
      if (m_bits == 16U)
        m_calTxA = now;
      else if (m_bits == 16U + 256U)
        m_calTxB = now;
    }
  }

  return true;
}

// ---- Main loop ------------------------------------------------------------

void CDMRSFR::process()
{
  if (!m_on || m_modemState_prev != STATE_DMR || m_calState != STATE_IDLE || m_duplex)
    return;
  if (m_modemState != STATE_IDLE && m_modemState != STATE_DMR)
    return;

  receive();
  transmit();

  if (m_state != SFR_NONE || isSending())
    m_modeTimerCnt = 0U;                        // holds the mode scan

  io.setDecode(m_state != SFR_NONE);
}

// Only DMR radios key 30 ms in every 60: the level shows it whatever mode the
// receiver is set to, long before the scan would come round to a sync.
bool CDMRSFR::watch()
{
  uint32_t now = SFR_CYCLES;
  if (now - m_wLast < 500U * CYC_US)
    return false;

  if (now - m_wLast > 20000U * CYC_US) {        // it wasn't being watched
    m_wLevel = int16_t(io.readRSSI() * 16U);
    m_wFloor = 0U;
    m_wUp    = false;
    m_wShape = false;
    m_wSame  = 0U;
    m_wEdge  = now;
  }
  m_wLast = now;

  if (m_wHold && now - m_wJump > 2000U * 1000U * CYC_US)
    m_wHold = false;

  // Smoothed over some 4 ms, as noise alone reads 6 dB up and down, in
  // 1/16 dB; at most 18 dB over the weakest, or a strong signal
  // would take too long to fade
  int16_t read = int16_t(io.readRSSI() * 16U);
  if (m_wFloor > 288U && read < int16_t(m_wFloor - 288U))
    read = int16_t(m_wFloor - 288U);
  m_wLevel = int16_t(m_wLevel + (read - m_wLevel) / 8);
  uint16_t level = uint16_t(m_wLevel);
  if (level >= m_wFloor) {
    m_wFloor = level;
    m_wDecay = 0U;
  } else if (++m_wDecay >= 200U) {               // 1 dB in 100 ms
    m_wFloor -= 16U;
    m_wDecay = 0U;
  }

  // Two readings in a row to change, with some hysteresis
  bool up = level + (m_wUp ? 7U : 11U) * 16U <= m_wFloor;
  if (up == m_wUp) {
    m_wSame = 0U;
    return false;
  }
  if (++m_wSame < 2U)
    return false;
  m_wSame = 0U;
  m_wUp   = up;

  uint32_t since = now - m_wEdge;
  if (!up) {
    m_wShape = since > 20000U * CYC_US && since < 37000U * CYC_US;
    return false;
  }

  bool jump = m_wShape && since > 53000U * CYC_US && since < 67000U * CYC_US && !m_wHold;
  m_wEdge  = now;
  m_wShape = false;
  if (jump) {
    m_wHold = true;                             // not again at once if it's no use
    m_wJump = now;
    m_cJump++;
  }
  return jump;
}

void CDMRSFR::host()
{
  m_hostAt = SFR_CYCLES;
}

// Nothing is repeated without a program in charge. MMDVMHost asks for the
// status all the time, but may be silent for several seconds while it starts.
void CDMRSFR::checkHost()
{
  if (m_on && !m_txOn && !m_armed && SFR_CYCLES - m_hostAt > 30000000U * CYC_US) {
    reset();
    io.setDecode(false);
    m_on = false;
  }
}

// The processor's clock may be 0.3% off (seen in a MMDVM_HS_Dual_Hat), which is
// two bits from one burst to the next. The ADF7021 has a TCXO: its bit clock
// says how many cycles there are in 60 ms (576 bits). Exact when sending; while
// receiving it follows the signal or the noise, good enough until the first time.
void CDMRSFR::calibrate(uint32_t cycles, bool exact)
{
  int32_t off = int32_t(cycles - CYC_FRAME);
  if (off > int32_t(CYC_FRAME / 64U) || off < -int32_t(CYC_FRAME / 64U))
    return;

  uint8_t level = exact ? 2U : 1U;
  if (level < m_calLevel)
    return;

  if (level == m_calLevel)
    m_cycFrame += int32_t(cycles - m_cycFrame) / 8;
  else
    m_cycFrame = cycles;
  m_calLevel = level;
}

void CDMRSFR::receive()
{
  const uint32_t cycBit = m_cycFrame / 576U;

  while (m_tailPtr != m_head) {
    uint32_t e = m_ring[m_tailPtr];
    m_tailPtr  = (m_tailPtr + 1U) & (SFR_RING - 1U);

    uint32_t t = e & ~1U;
    uint32_t gap = t - m_last;
    if (gap > 2U * CYC_BIT)                     // we were sending
      m_run = 0U;
    m_last = t;

    if (gap > CYC_BIT + CYC_BIT / 2U) {
      m_calBits = 0U;
      m_calAt   = t;
    } else if (++m_calBits >= CAL_BITS) {
      calibrate((t - m_calAt) / (CAL_BITS / 64U) * 9U, false);
      m_calBits = 0U;
      m_calAt   = t;
    }

    m_pattern = (m_pattern << 1) | (e & 1U);
    if (m_run < 200U)
      m_run++;
    if (m_run < DMR_SYNC_LENGTH_BITS)
      continue;

    uint8_t limit = m_state == SFR_NONE ? SYNC_ERRS_IDLE : SYNC_ERRS_CALL;
    uint64_t p = m_pattern & DMR_SYNC_BITS_MASK;
    uint8_t sync = 0U;
    if (countBits64(p ^ DMR_MS_DATA_SYNC_BITS) <= limit)
      sync = CTRL_DATA;
    else if (countBits64(p ^ DMR_MS_VOICE_SYNC_BITS) <= limit)
      sync = CTRL_VOICE;
    if (sync == 0U)
      continue;

    uint32_t t0 = t - SYNC_LAST * cycBit;
    if (m_state != SFR_NONE || m_pending) {
      int32_t err = int32_t(t0 - m_t0);
      if (err > int32_t(4U * CYC_BIT) || err < -int32_t(4U * CYC_BIT))
        continue;                               // another call, or chance
      m_error = int16_t(err / int32_t(CYC_US));
    }

    m_t0      = t0;
    m_sync    = sync;
    m_pending = true;
    m_cSync++;
    m_modeTimerCnt = 0U;
#if defined(SEND_RSSI_DATA)
    if (!isSending())                           // shares the register pins
      m_rssi = io.readRSSI();
#endif
  }

  if (!m_pending)
    return;

  if (int32_t(SFR_CYCLES - (m_t0 + (BURST_BITS + 1U) * cycBit)) >= 0)
    finish();
}

static uint16_t embCode(uint8_t d)
{
  static const uint16_t ROWS[] = {0x0273U, 0x04E5U, 0x09C9U, 0x11E2U, 0x21B7U, 0x411EU, 0x804FU};

  uint16_t c = 0U;
  for (uint8_t i = 0U; i < 7U; i++) {
    if (d & (1U << i))
      c ^= ROWS[i];
  }
  return c;
}

// QR(16,7) of the EMB: our color code and at most two wrong bits. It goes on
// corrected, with the outbound color code.
bool CDMRSFR::emb()
{
  uint8_t* f = m_frame + 1U;
  uint16_t v = (uint16_t(f[13U] & 0x0FU) << 12) | (uint16_t(f[14U] & 0xF0U) << 4) |
               (uint16_t(f[18U] & 0x0FU) << 4)  | (f[19U] >> 4);

  for (uint8_t low = 0U; low < 8U; low++) {
    if (countBits16(embCode(uint8_t(m_colorCode << 3) | low) ^ v) > 2U)
      continue;

    m_lcss = low & 3U;
    v = embCode(uint8_t(outCC() << 3) | low);
    f[13U] = (f[13U] & 0xF0U) | (v >> 12);
    f[14U] = (f[14U] & 0x0FU) | ((v >> 4) & 0xF0U);
    f[18U] = (f[18U] & 0xF0U) | ((v >> 4) & 0x0FU);
    f[19U] = (f[19U] & 0x0FU) | ((v << 4) & 0xF0U);
    return true;
  }

  return false;
}

void CDMRSFR::putSync()
{
  uint64_t s = m_sync == CTRL_DATA ? DMR_MS_DATA_SYNC_BITS : DMR_MS_VOICE_SYNC_BITS;
  for (uint8_t i = 0U; i < DMR_SYNC_LENGTH_BITS; i++)
    setBit(m_frame + 1U, SYNC_LAST - i, ((s >> i) & 1U) != 0U);
}

// Another repeater on the frequency would send back what this one repeats, and
// the end of a call would go round for ever. That comes 180 ms after it was
// first received: the same bits, and the same place in the superframe, which
// 180 ms later can't be so in the call itself, even if it's all silence.
bool CDMRSFR::echo(uint8_t type)
{
  bool found = false;

  for (uint8_t i = 0U; i < SFR_PAST && !found; i++) {
    uint32_t age = m_t0 - m_past[i].t;
    if (m_past[i].type != type || age > 1000000U * CYC_US)
      continue;
    int32_t off = int32_t(age - 3U * m_cycFrame);
    if (m_state != SFR_NONE && (off > int32_t(2000U * CYC_US) || off < -int32_t(2000U * CYC_US)))
      continue;

    uint8_t errs = 0U;
    for (uint8_t k = 0U; k < 8U; k++)
      errs += countBits8(m_past[i].data[k] ^ m_frame[k + 1U]);
    found = errs <= 14U;
  }

  if (!found) {
    m_same = 0U;
    return false;
  }

  // Headers, preambles and data may well be repeated by the radio: not for long
  if ((type & CTRL_DATA) != 0U && type != (CTRL_DATA | DT_TERMINATOR_WITH_LC) && m_same < 20U) {
    m_same++;
    return false;
  }

  m_cEcho++;
  return true;
}

void CDMRSFR::queue(uint8_t type)
{
  m_past[m_pastPtr].t    = m_t0;
  m_past[m_pastPtr].type = type;
  for (uint8_t k = 0U; k < 8U; k++)
    m_past[m_pastPtr].data[k] = m_frame[k + 1U];
  m_pastPtr = (m_pastPtr + 1U) % SFR_PAST;

  m_cRx++;
  if (m_qLen >= SFR_QUEUE) {
    m_cLate++;
    return;
  }
  uint8_t i = (m_qHead + m_qLen) % SFR_QUEUE;
  m_q[i].t = m_t0 + m_cycFrame + m_cycFrame / 2U;
  for (uint8_t k = 0U; k < DMR_FRAME_LENGTH_BYTES; k++)
    m_q[i].data[k] = m_frame[k + 1U];
  m_qLen++;
}

// An echo in the place of a burst of the call
void CDMRSFR::skip()
{
  if (m_state == SFR_NONE)
    return;
  m_n = m_n >= 5U ? 0U : m_n + 1U;
  lost();
}

void CDMRSFR::lost()
{
  m_cBad++;
  if (++m_lost >= MAX_LOST) {
    serial.writeDMRLost(true);
    m_state = SFR_NONE;
  }
}

// A burst's time is over: put its bits in place by their time stamps
void CDMRSFR::finish()
{
  for (uint8_t i = 0U; i < sizeof(m_frame); i++)
    m_frame[i] = 0U;

  const uint32_t cycBit = m_cycFrame / 576U;
  uint16_t count = 0U;
  uint16_t ptr   = m_head;
  for (uint16_t n = 0U; n < SFR_RING - 8U; n++) {
    ptr = (ptr - 1U) & (SFR_RING - 1U);
    uint32_t e = m_ring[ptr];
    int32_t  d = int32_t((e & ~1U) - m_t0) + int32_t(cycBit / 2U);
    if (d < 0)
      break;
    uint32_t k = uint32_t(d) / cycBit;
    if (k < BURST_BITS) {
      setBit(m_frame + 1U, k, (e & 1U) != 0U);
      count++;
    }
  }
  uint8_t seen = count < 200U ? 0U : (count > 400U ? 200U : uint8_t(count - 200U));
  if (seen < m_minBits)
    m_minBits = seen;

  bool rssi = false;
  bool send = false;
  uint8_t type = CTRL_VOICE;

  if (m_sync == CTRL_DATA) {
    uint8_t colorCode, dataType;
    CDMRSlotType slotType;
    slotType.decode(m_frame + 1U, colorCode, dataType);

    type = CTRL_DATA | dataType;
    if (colorCode == m_colorCode && echo(type)) {
      skip();
    } else if (colorCode == m_colorCode) {
      m_lost = 0U;
      m_n    = 0U;
      putSync();
      m_frame[0U] = CTRL_DATA | dataType;
      rssi = send = true;

      switch (dataType) {
        case DT_VOICE_LC_HEADER:
        case DT_VOICE_PI_HEADER:
          if (m_state == SFR_NONE)
            m_cCalls++;
          m_state = SFR_VOICE;
          break;
        case DT_DATA_HEADER:
          m_state = SFR_DATA;
          break;
        case DT_RATE_12_DATA:
        case DT_RATE_34_DATA:
        case DT_RATE_1_DATA:
          rssi = send = m_state == SFR_DATA;
          break;
        default:                                // terminator, CSBK
          m_state = SFR_NONE;
          break;
      }
      slotType.encode(outCC(), dataType, m_frame + 1U);
    } else if (m_state != SFR_NONE) {
      lost();
    }
  } else if (m_sync == CTRL_VOICE && echo(type)) {
    skip();
  } else if (m_sync == CTRL_VOICE) {
    putSync();
    m_frame[0U] = CTRL_VOICE;
    if (m_state == SFR_NONE)
      m_cCalls++;
    m_state = SFR_VOICE;
    m_lost  = 0U;
    m_n     = 0U;
    rssi = send = true;
  } else if (m_state == SFR_VOICE) {
    // The superframe goes on counting through a bad burst
    if (m_n >= 5U) {
      m_frame[0U] = CTRL_VOICE;
      m_n = 0U;
    } else {
      m_frame[0U] = ++m_n;
    }
    if (m_n != 0U && emb() && !echo(m_lcss)) {
      m_lost = 0U;
      send = true;
      type = m_lcss;
    } else {
      lost();
    }
    if (m_state != SFR_NONE)
      serial.writeDMRData(true, m_frame, DMR_FRAME_LENGTH_BYTES + 1U);
  } else if (m_state == SFR_DATA) {
    lost();
  }

  if (send)
    queue(type);

  if (rssi) {
#if defined(SEND_RSSI_DATA)
    m_frame[34U] = (m_rssi >> 8) & 0xFFU;
    m_frame[35U] = (m_rssi >> 0) & 0xFFU;
    serial.writeDMRData(true, m_frame, DMR_FRAME_LENGTH_BYTES + 3U);
#else
    serial.writeDMRData(true, m_frame, DMR_FRAME_LENGTH_BYTES + 1U);
#endif
  }

  // The next one, 60 ms on
  m_sync    = 0U;
  m_t0     += m_cycFrame;
  m_pending = m_state != SFR_NONE;
}

void CDMRSFR::transmit()
{
  if (m_txOn) {
    m_wasOn = true;
    if (!m_rxLoaded && m_pos >= 0) {
      // Register 0 for receive, now; the interrupt gives the strobe
      AD7021_control_word = ADF7021_RX_REG0;
      Send_AD7021_control(false);
      m_rxLoaded = true;
    }
    return;
  }

  if (m_wasOn && !m_armed) {
    m_wasOn = false;
    m_cTx++;
    io.PTT_pin(LOW);
    calibrate((m_calTxB - m_calTxA) / 4U * 9U, true);
  }

  if (m_armed || m_qLen == 0U)
    return;

  int32_t ahead = int32_t(m_q[m_qHead].t - SFR_CYCLES);
  if (ahead > int32_t(12000U * CYC_US))
    return;

  if (ahead < int32_t((m_lead + 300U) * CYC_US + TX_LATENCY) || ::m_tx) {
    m_cLate++;
  } else {
    for (uint8_t k = 0U; k < DMR_FRAME_LENGTH_BYTES; k++)
      m_tx[k] = m_q[m_qHead].data[k];
    m_payAt = m_q[m_qHead].t - TX_LATENCY + uint32_t(int32_t(m_trim) * int32_t(CYC_US));
    m_onAt  = m_payAt - m_lead * CYC_US;
    AD7021_control_word = ADF7021_TX_REG0;
    Send_AD7021_control(false);
    m_rxLoaded = false;
    m_armed    = true;
    io.PTT_pin(HIGH);
  }
  m_qHead = (m_qHead + 1U) % SFR_QUEUE;
  m_qLen--;
}

// ---- Serial: MMDVM_SFR ----------------------------------------------------
// on, lead (10 us), trim (signed, 10 us), tail (bits, even), ramp (0-7) and,
// optional, the color code of what is repeated (else the one received)

uint8_t CDMRSFR::command(const uint8_t* data, uint8_t length)
{
  // One byte is the switch alone, what a host sends
  if (length != 1U && length < 5U)
    return 4U;
  if (length >= 5U && (data[1U] < 5U || data[1U] > 200U || (data[3U] & 1U) != 0U || data[3U] > 30U || data[4U] > 7U))
    return 4U;
  if (m_armed || m_txOn)
    return 5U;

  if (data[0U] != 0U && !m_counter)
    return 6U;

  reset();
  io.setDecode(false);
  m_on = data[0U] != 0U;

  if (length >= 5U) {
    m_lead  = data[1U] * 10U;
    m_trim  = int16_t(int8_t(data[2U])) * 10;
    m_tail  = data[3U];
    m_ramp  = data[4U];
    m_outCC = length > 5U && data[5U] < 16U ? data[5U] : 255U;
  }

  return 0U;
}

uint8_t CDMRSFR::status(uint8_t* reply) const
{
  int32_t s = int32_t(m_started - m_payAt) / int32_t(CYC_US);
  const uint16_t v[] = {m_cCalls, m_cSync, m_cRx, m_cTx, m_cLate, m_cBad, uint16_t(m_error), uint16_t(int16_t(s)), m_rssi, m_minBits, m_edge[0U], m_cEcho, uint16_t(int16_t(int32_t(m_cycFrame - CYC_FRAME) * 25 / 108)), freeStack(), m_cJump};

  uint8_t n = 0U;
  reply[n++] = m_on ? 1U : 0U;
  reply[n++] = uint8_t(m_lead / 10U);
  reply[n++] = uint8_t(int8_t(m_trim / 10));
  reply[n++] = m_tail;
  reply[n++] = m_ramp;
  for (uint8_t i = 0U; i < sizeof(v) / sizeof(v[0U]); i++) {
    reply[n++] = v[i] >> 8;
    reply[n++] = v[i] & 0xFFU;
  }
  return n;
}

#endif
