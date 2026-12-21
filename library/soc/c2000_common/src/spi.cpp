// SPDX-License-Identifier: Apache-2.0
// C2000 SPI module (plan step M8). Register layout: C2000Ware f2838x/f2837xd hw_spi.h; behaviour
// from driverlib spi.h/spi.c and the TRM SPI chapter as summarised in DOGRULAMA_NOTLARI.md
// ("I2C ve SPI (M8)", A-SPI1..).
#include "dt/soc/c2000/spi.hpp"

#include <algorithm>

namespace dt::soc::c2000 {

namespace {
constexpr uint32_t kCCR = 0x0, kCTL = 0x1, kSTS = 0x2, kBRR = 0x4, kRXEMU = 0x6, kRXBUF = 0x7, kTXBUF = 0x8,
                   kDAT = 0x9, kFFTX = 0xA, kFFRX = 0xB, kFFCT = 0xC, kPRI = 0xF;
constexpr uint16_t kINT_FLAG = 0x40, kOVERRUN = 0x80, kBUFFULL = 0x20;
}  // namespace

void Spi::reset() {
  // Reset values (TRM register tables): SPIFFTX 0xA000, SPIFFRX 0x201F [A-SPI1]
  ccr_ = 0; ctl_ = 0; sts_ = 0; brr_ = 0; rxbuf_ = 0; txbuf_ = 0; dat_ = 0;
  fftx_ = 0xA000; ffrx_ = 0x201F; ffct_ = 0; pri_ = 0;
  txbuf_full_ = dat_pending_ = shifting_ = false;
  left_ps_ = gap_ps_ = 0;
  ste_active_ = false;
  txf_.clear(); rxf_.clear();
  rx_level_ = tx_level_ = false;
}

double Spi::bit_rate() const {
  const double l = lspclk_hz_ > 0 ? lspclk_hz_ : 2.5e6;
  return brr_ <= 2 ? l / 4.0 : l / double(brr_ + 1);
}

uint64_t Spi::clock_ps() const { return std::max<uint64_t>(1, uint64_t(double(kPsPerS) / bit_rate() + 0.5)); }

uint16_t Spi::read(uint32_t off, const BusCtx& c) {
  switch (off) {
    case kCCR: return ccr_;
    case kCTL: return ctl_;
    case kSTS: return uint16_t(sts_ | (txbuf_full_ ? kBUFFULL : 0));
    case kBRR: return brr_;
    case kRXEMU: return fifo_on() && !rxf_.empty() ? rxf_.front() : rxbuf_;   // no side effect
    case kRXBUF: {
      if (c.debug) return fifo_on() && !rxf_.empty() ? rxf_.front() : rxbuf_;
      if (fifo_on()) {
        if (!rxf_.empty()) { rxbuf_ = rxf_.front(); rxf_.pop_front(); }
        ffrx_ &= uint16_t(~0x0080);   // level changed: re-evaluate RXFFINT
      } else {
        sts_ &= uint16_t(~kINT_FLAG);  // reading SPIRXBUF clears INT_FLAG [A-SPI4]
      }
      const uint16_t v = rxbuf_;
      update_irqs();
      return v;
    }
    case kTXBUF: return txbuf_;
    case kDAT: return dat_;
    case kFFTX: return uint16_t((fftx_ & ~0x1F00) | (std::min<size_t>(txf_.size(), 16) << 8));
    case kFFRX: return uint16_t((ffrx_ & ~0x1F00) | (std::min<size_t>(rxf_.size(), 16) << 8));
    case kFFCT: return ffct_;
    case kPRI: return pri_;
    default: return 0;
  }
}

void Spi::write(uint32_t off, uint16_t v, const BusCtx& c) {
  switch (off) {
    case kCCR: {
      const bool was_reset = in_reset();
      ccr_ = uint16_t(v & 0xFF);
      if (in_reset() && !was_reset) {
        // SPISWRESET = 0: OVERRUN, INT_FLAG and BUFFULL cleared, the character in progress is
        // abandoned (driverlib SPI_clearInterruptStatus toggles it to clear INT_FLAG) [A-SPI4]
        sts_ = 0;
        txbuf_full_ = dat_pending_ = shifting_ = false;
        left_ps_ = gap_ps_ = 0;
        ste_active_ = false;
      }
      if ((ccr_ & 0x20) && on_event) on_event("spi_not_modelled", "high-speed mode (HS_MODE): normal timing");
      break;
    }
    case kCTL:
      ctl_ = uint16_t(v & 0x1F);
      if (!master() && (ctl_ & 0x02) && !slave_noted_ && on_event) {
        slave_noted_ = true;
        on_event("spi_not_modelled", "peripheral (slave) mode");
      }
      break;
    case kSTS:
      if (v & kOVERRUN) sts_ &= uint16_t(~kOVERRUN);   // write 1 to clear
      break;
    case kBRR: brr_ = uint16_t(v & 0x7F); break;
    case kTXBUF: {
      txbuf_ = v;
      if (c.debug) break;
      if (fifo_on()) {
        if ((fftx_ & 0x2000) && txf_.size() < 16) txf_.push_back(v);
        fftx_ &= uint16_t(~0x0080);
      } else if (!shifting_ && !dat_pending_ && !in_reset() && master()) {
        dat_ = v;                // shift register free: straight into SPIDAT
        dat_pending_ = true;
      } else {
        txbuf_full_ = true;      // waits in SPITXBUF (BUFFULL)
      }
      break;
    }
    case kDAT:
      dat_ = v;
      if (!c.debug && !shifting_ && master()) dat_pending_ = true;   // writing SPIDAT starts a character
      break;
    case kFFTX: {
      if (v & 0x0040) { fftx_ &= uint16_t(~0x0080); tx_level_ = false; }   // TXFFINTCLR: set again = new edge
      fftx_ = uint16_t((fftx_ & 0x0080) | (v & 0xE03F));
      if (!(fftx_ & 0x2000) || !(fftx_ & 0x8000)) txf_.clear();   // TXFIFO reset / SPIRST
      break;
    }
    case kFFRX: {
      if (v & 0x0040) { ffrx_ &= uint16_t(~0x0080); rx_level_ = false; }   // RXFFINTCLR
      if (v & 0x4000) ffrx_ &= uint16_t(~0x8000);   // RXFFOVFCLR
      ffrx_ = uint16_t((ffrx_ & 0x8080) | (v & 0x203F));
      if (!(ffrx_ & 0x2000)) rxf_.clear();
      break;
    }
    case kFFCT: ffct_ = uint16_t(v & 0xFF); break;
    case kPRI:
      pri_ = uint16_t(v & 0x33);
      if ((pri_ & 0x01) && on_event) on_event("spi_not_modelled", "3-wire mode (TRIWIRE)");
      break;
    default: break;
  }
  if (!c.debug) try_start();
  update_irqs();
}

bool Spi::next_ready() const {
  if (fifo_on()) return !txf_.empty() && (ffct_ & 0xFF) == 0;
  return txbuf_full_;
}

void Spi::try_start() {
  if (shifting_ || gap_ps_ > 0 || in_reset() || !master()) return;
  if (dat_pending_) {
    dat_pending_ = false;
  } else if (fifo_on() && !txf_.empty()) {
    dat_ = txf_.front();
    txf_.pop_front();
    fftx_ &= uint16_t(~0x0080);
  } else if (!fifo_on() && txbuf_full_) {
    dat_ = txbuf_;
    txbuf_full_ = false;
  } else {
    return;
  }
  shifting_ = true;
  cur_bits_ = char_bits();
  left_ps_ = uint64_t(cur_bits_) * clock_ps();
  cs_begin_ = !ste_active_;
  ste_active_ = true;
}

void Spi::end_char() {
  shifting_ = false;
  const unsigned n = cur_bits_;
  const uint16_t mask = n >= 16 ? 0xFFFF : uint16_t((1u << n) - 1);
  SpiXfer x;
  x.bits = n;
  x.talk = ctl_ & 0x02;
  x.mosi = x.talk ? uint16_t((dat_ >> (16 - n)) & mask) : mask;    // left-justified in SPIDAT
  x.miso = mask;
  x.sclk_hz = bit_rate();
  const bool pol = ccr_ & 0x40, pha = ctl_ & 0x08;
  x.mode = uint8_t((pol ? 2 : 0) | (pha ? 0 : 1));                 // [A-SPI2]
  x.cs_begin = cs_begin_;
  x.cs_end = !next_ready();
  x.t_ps = now_ps_;
  if (ccr_ & 0x10) x.miso = x.mosi;          // SPILBK: SOMI = SIMO inside the module, nothing on the pins
  else if (on_frame) on_frame(x);
  if (x.cs_end) ste_active_ = false;
  // the shift register: received bits enter at the bottom, SPIRXBUF = SPIDAT [A-SPI5]
  dat_ = n >= 16 ? uint16_t(x.miso) : uint16_t((uint32_t(dat_) << n) | (x.miso & mask));
  if (fifo_on()) {
    if (rxf_.size() < 16) rxf_.push_back(dat_);
    else ffrx_ |= 0x8000;                    // RXFFOVF: the word is lost
    ffrx_ &= uint16_t(~0x0080);
    if ((ffct_ & 0xFF) && !txf_.empty()) gap_ps_ = uint64_t(ffct_ & 0xFF) * clock_ps();   // TXDLY
  } else {
    if (sts_ & kINT_FLAG) sts_ |= kOVERRUN;  // previous character not read
    rxbuf_ = dat_;
    sts_ |= kINT_FLAG;
  }
  try_start();
}

void Spi::advance(uint64_t ps) {
  while (ps > 0) {
    if (shifting_) {
      if (left_ps_ > ps) { left_ps_ -= ps; now_ps_ += ps; return; }
      ps -= left_ps_;
      now_ps_ += left_ps_;
      left_ps_ = 0;
      end_char();
      update_irqs();
      continue;
    }
    if (gap_ps_ > 0) {
      if (gap_ps_ > ps) { gap_ps_ -= ps; now_ps_ += ps; return; }
      ps -= gap_ps_;
      now_ps_ += gap_ps_;
      gap_ps_ = 0;
      try_start();
      update_irqs();
      continue;
    }
    now_ps_ += ps;
    return;
  }
}

uint64_t Spi::ps_to_event() const {
  if (shifting_) return std::max<uint64_t>(1, left_ps_);
  if (gap_ps_ > 0) return gap_ps_;
  return ~uint64_t(0);
}

void Spi::update_irqs() {
  bool rx = false, tx = false;
  if (fifo_on()) {
    // TXFFINT when TXFFST <= TXFFIL, RXFFINT when RXFFST >= RXFFIL (driverlib SPI_setFIFOInterruptLevel)
    if ((fftx_ & 0x2000) && txf_.size() <= unsigned(fftx_ & 0x1F)) fftx_ |= 0x0080;
    if ((ffrx_ & 0x2000) && rxf_.size() >= unsigned(ffrx_ & 0x1F)) ffrx_ |= 0x0080;
    tx = (fftx_ & 0x0080) && (fftx_ & 0x0020);
    rx = (ffrx_ & 0x0080) && (ffrx_ & 0x0020);
  } else {
    // SPIINT (on the RX line): INT_FLAG with SPIINTENA, OVERRUN with OVERRUNINTENA
    rx = ((sts_ & kINT_FLAG) && (ctl_ & 0x01)) || ((sts_ & kOVERRUN) && (ctl_ & 0x10));
  }
  if (rx && !rx_level_ && on_rx_irq) on_rx_irq();
  if (tx && !tx_level_ && on_tx_irq) on_tx_irq();
  rx_level_ = rx;
  tx_level_ = tx;
}

}  // namespace dt::soc::c2000
