// SPDX-License-Identifier: Apache-2.0
// C2000 SPI module (plan step M8), shared by the C28x device models: F2837xD SPIA-C and F2838x
// SPIA-D use the same block (C2000Ware f2837xd and f2838x hw_spi.h: same offsets and bits).
// Bus frame: 0x10 words per module (SPIA 0x6100, SPIB 0x6110, SPIC 0x6120, SPID 0x6130).
//
// Modelled: controller (master) mode, 1-16 bit characters, the shift register (data written
// left-justified into SPIDAT/SPITXBUF, received data right-justified in SPIRXBUF with the rest
// of the shifted word above it), SPITXBUF double buffering (BUFFULL), INT_FLAG and OVERRUN,
// SPIRXEMU, the 16-word TX and RX FIFOs (levels, interrupts, RXFFOVF, TXDLY), SPISWRESET,
// SPIRST, internal loopback (SPILBK), TALK = 0 (SIMO not driven), the bit rate from SPIBRR
// and LSPCLK, clock polarity and phase. Not modelled (event "spi_not_modelled"): peripheral
// (slave) mode, 3-wire mode (TRIWIRE), high-speed mode timing (HS_MODE).
// Assumptions: DOGRULAMA_NOTLARI.md, "I2C ve SPI (M8)" (A-SPI1..).
//
// The bus is frame level, one call per character as the spi_frame/spi_link protocol of the
// board (dt/iface/spi_frame.hpp, dt/iface/spi_link.hpp SP1-SP4): on_frame() is called when the
// character has been shifted (end of its last clock); the target puts its MISO bits in place.
// Nobody on the bus: MISO reads all ones.
#pragma once

#include <cstdint>
#include <deque>
#include <functional>
#include <string>

#include "dt/soc/c2000/periph.hpp"

namespace dt::soc::c2000 {

struct SpiXfer {
  unsigned bits = 8;        // character length (SPICHAR + 1)
  uint16_t mosi = 0xFFFF;   // SIMO bits, right-aligned (sent MSB first); all ones when TALK = 0
  uint16_t miso = 0xFFFF;   // SOMI bits, right-aligned: the target fills them
  double sclk_hz = 0;
  uint8_t mode = 0;         // Motorola SPI mode (CPOL << 1) | CPHA [A-SPI2]
  bool cs_begin = true;     // SPISTE goes active with this character [A-SPI3]
  bool cs_end = true;       // SPISTE goes inactive after it
  bool talk = true;         // SIMO driven (CTL.TALK)
  uint64_t t_ps = 0;        // module time at the end of the character
};

class Spi : public Peripheral {
 public:
  explicit Spi(char name) : name_(name) { reset(); }
  const char* kind() const override { return "spi"; }
  uint16_t read(uint32_t off, const BusCtx& c) override;
  void write(uint32_t off, uint16_t v, const BusCtx& c) override;
  void reset() override;
  void advance(uint64_t ps) override;
  uint64_t ps_to_event() const override;

  void set_lspclk_hz(double hz) { lspclk_hz_ = hz; }
  double bit_rate() const;    // SPICLK: LSPCLK / (SPIBRR + 1), SPIBRR 0..2 -> LSPCLK / 4
  char name() const { return name_; }
  uint64_t now_ps() const { return now_ps_; }
  bool busy() const { return shifting_; }

  std::function<void(SpiXfer&)> on_frame;          // the SPI bus (see above)
  std::function<void()> on_rx_irq, on_tx_irq;      // pulses to the PIE: SPIRXINT / SPITXINT
  std::function<void(const std::string& what, const std::string& detail)> on_event;

 private:
  bool in_reset() const { return !(ccr_ & 0x80); }                        // SPISWRESET = 0
  bool fifo_on() const { return (fftx_ & 0x4000) && (fftx_ & 0x8000); }   // SPIFFENA & SPIRST
  bool master() const { return ctl_ & 0x04; }
  unsigned char_bits() const { return (ccr_ & 0xF) + 1u; }
  uint64_t clock_ps() const;
  bool next_ready() const;
  void try_start();
  void end_char();
  void update_irqs();

  char name_;
  double lspclk_hz_ = 2.5e6;
  uint64_t now_ps_ = 0;
  uint16_t ccr_ = 0, ctl_ = 0, sts_ = 0, brr_ = 0, rxbuf_ = 0, txbuf_ = 0, dat_ = 0;
  uint16_t fftx_ = 0, ffrx_ = 0, ffct_ = 0, pri_ = 0;
  bool txbuf_full_ = false;      // non-FIFO: a character waits in SPITXBUF
  bool dat_pending_ = false;     // SPIDAT written while idle: start shifting it
  bool shifting_ = false;
  uint64_t left_ps_ = 0;         // time left of the running character
  uint64_t gap_ps_ = 0;          // FIFO TXDLY gap before the next character
  bool ste_active_ = false;      // SPISTE active (between cs_begin and cs_end)
  bool cs_begin_ = true;         // the running character started an SPISTE-active period
  unsigned cur_bits_ = 8;
  std::deque<uint16_t> txf_, rxf_;
  bool rx_level_ = false, tx_level_ = false;
  bool slave_noted_ = false;
};

}  // namespace dt::soc::c2000
