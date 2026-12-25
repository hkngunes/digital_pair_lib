// SPDX-License-Identifier: Apache-2.0
#include "dt/soc/tm4c123/gpio/gpio_core.hpp"

#include <cstdio>
#include <stdexcept>

namespace dt::soc::tm4c123::gpio {

using dt::obs::Level;

const char* to_string(PadDrive d) {
  switch (d) {
    case PadDrive::HiZ: return "hiz";
    case PadDrive::PullDown: return "pull_down";
    case PadDrive::PullUp: return "pull_up";
    case PadDrive::Low: return "low";
    case PadDrive::High: return "high";
  }
  return "?";
}

const char* to_string(PadState s) {
  switch (s) {
    case PadState::Low: return "low";
    case PadState::High: return "high";
    case PadState::Floating: return "floating";
    case PadState::Conflict: return "conflict";
  }
  return "?";
}

PadState resolve(PadDrive a, PadDrive b) {
  const bool hi = a == PadDrive::High || b == PadDrive::High;
  const bool lo = a == PadDrive::Low || b == PadDrive::Low;
  const bool pu = a == PadDrive::PullUp || b == PadDrive::PullUp;
  const bool pd = a == PadDrive::PullDown || b == PadDrive::PullDown;
  if (hi && lo) return PadState::Conflict;
  if (hi) return PadState::High;
  if (lo) return PadState::Low;
  if (pu && !pd) return PadState::High;
  if (pd && !pu) return PadState::Low;
  return PadState::Floating;
}

// ---------------------------------------------------------------- config ----
PortConfig PortConfig::tm4c123(char port) {
  PortConfig c;
  c.port = port;
  switch (port) {  // bases [S-1], IRQ numbers [S-3], locked pins [S-1], reset values [G-1]
    case 'A':
      c.apb_base = 0x40004000; c.ahb_base = 0x40058000; c.irq = 0;
      c.pctl_reset = 0x00222211;  // PA[1:0] UART0 (1), PA[5:2] SSI0 (2), AFSEL still 0
      break;
    case 'B':
      c.apb_base = 0x40005000; c.ahb_base = 0x40059000; c.irq = 1;
      c.pctl_reset = 0x00003300;  // PB[3:2] I2C0 (3)
      break;
    case 'C':
      c.apb_base = 0x40006000; c.ahb_base = 0x4005A000; c.irq = 2;
      c.commit_locked = 0x0F;     // PC[3:0] JTAG/SWD
      c.afsel_reset = 0x0F; c.den_reset = 0x0F; c.pur_reset = 0x0F; c.pctl_reset = 0x00001111;
      break;
    case 'D':
      c.apb_base = 0x40007000; c.ahb_base = 0x4005B000; c.irq = 3;
      c.commit_locked = 0x80;     // PD7 (NMI)
      break;
    case 'E':
      c.apb_base = 0x40024000; c.ahb_base = 0x4005C000; c.irq = 4;
      c.pin_mask = 0x3F;          // PE0..PE5
      break;
    case 'F':
      c.apb_base = 0x40025000; c.ahb_base = 0x4005D000; c.irq = 30;
      c.pin_mask = 0x1F;          // PF0..PF4
      c.commit_locked = 0x01;     // PF0 (NMI)
      break;
    default:
      throw std::invalid_argument(std::string("gpio port '") + port +
                                  "' does not exist on TM4C123GH6PM; expected A, B, C, D, E or F");
  }
  return c;
}

// ------------------------------------------------------------------ port ----
Port::Port(const PortConfig& cfg, std::string source) : cfg_(cfg), pins_(cfg.pin_mask), pub_(std::move(source)) {
  reset(0.0);
}

void Port::reset(double t_s) {
  data_ = dir_ = is_ = ibe_ = iev_ = im_ = ris_ = 0;
  dr4r_ = dr8r_ = odr_ = slr_ = amsel_ = adcctl_ = dmactl_ = 0;
  dr2r_ = 0xFF;                                    // all 8 bits exist on every port [G-13]
  afsel_ = cfg_.afsel_reset & pins_;
  den_ = cfg_.den_reset & pins_;
  pur_ = cfg_.pur_reset & pins_;
  pdr_ = cfg_.pdr_reset & pins_;
  pctl_ = cfg_.pctl_reset;
  locked_ = true;
  cr_ = 0xFF & ~cfg_.commit_locked;                // [G-13]
  for (unsigned p = 0; p < 8; ++p) {
    pad_[p] = PadState::Floating;
    drive_[p] = PadDrive::HiZ;
    for (auto& a : alt_[p]) a = PadDrive::HiZ;
  }
  din_ = 0;
  irq_prev_ = adc_prev_ = dma_prev_ = false;
  update(t_s);
}

void Port::emit(double t_s, const char* type, std::map<std::string, std::string> d, Level l) {
  if (pub_.enabled(l)) pub_.emit(t_s, type, std::move(d), l);
}

static std::string hex(uint32_t v) {
  char b[16];
  std::snprintf(b, sizeof b, "0x%X", v);
  return b;
}

BusResult Port::check(uint32_t offset, double t_s, Aperture ap, bool is_write) {
  if (ap == Aperture::Debug) return BusResult::Ok;
  if (!clock_enabled_) {  // [G-5]
    emit(t_s, "bus_error", {{"reason", "clock_gated"}, {"offset", hex(offset)}, {"access", is_write ? "write" : "read"},
                            {"hint", "RCGCGPIO bit for this port is 0"}}, Level::Error);
    return BusResult::ClockGated;
  }
  if ((ap == Aperture::Ahb) != ahb_selected_) {  // [G-6]
    emit(t_s, "bus_error", {{"reason", "wrong_aperture"}, {"offset", hex(offset)},
                            {"used", ap == Aperture::Ahb ? "ahb" : "apb"},
                            {"selected", ahb_selected_ ? "ahb" : "apb"},
                            {"hint", "GPIOHBCTL selects one aperture per port"}}, Level::Error);
    return BusResult::WrongAperture;
  }
  return BusResult::Ok;
}

uint32_t Port::read_reg(uint32_t offset, bool& reserved) const {
  reserved = false;
  if (offset <= reg::DATA_END) {
    const uint8_t sel = (offset >> 2) & 0xFF;
    const uint8_t out_pins = dir_ & ~afsel_;  // GPIO outputs read the data register [G-4]
    return static_cast<uint8_t>(((out_pins & data_) | (~out_pins & din_)) & sel & pins_);
  }
  switch (offset) {
    case reg::DIR: return dir_;
    case reg::IS: return is_;
    case reg::IBE: return ibe_;
    case reg::IEV: return iev_;
    case reg::IM: return im_;
    case reg::RIS: return ris_;
    case reg::MIS: return mis();
    case reg::ICR: return 0;          // write-only
    case reg::AFSEL: return afsel_;
    case reg::DR2R: return dr2r_;
    case reg::DR4R: return dr4r_;
    case reg::DR8R: return dr8r_;
    case reg::ODR: return odr_;
    case reg::PUR: return pur_;
    case reg::PDR: return pdr_;
    case reg::SLR: return slr_;
    case reg::DEN: return den_;
    case reg::LOCK: return locked_ ? 1u : 0u;  // [S-1][S-2]
    case reg::CR: return cr_;
    case reg::AMSEL: return amsel_;
    case reg::PCTL: return pctl_;
    case reg::ADCCTL: return adcctl_;
    case reg::DMACTL: return dmactl_;
    default: break;
  }
  if (offset >= reg::ID_FIRST && offset <= reg::ID_LAST) {
    // PeriphID4..7, PeriphID0..3, PCellID0..3 [G-11]
    static const uint8_t id[12] = {0x00, 0x00, 0x00, 0x00, 0x61, 0x00, 0x18, 0x01, 0x0D, 0xF0, 0x05, 0xB1};
    return id[(offset - reg::ID_FIRST) / 4];
  }
  reserved = true;
  return 0;
}

uint32_t Port::peek(uint32_t offset) const {
  bool reserved;
  return read_reg(offset & 0xFFC, reserved);
}

BusResult Port::read(uint32_t offset, uint32_t& value, double t_s, Aperture ap) {
  offset &= 0xFFC;
  const BusResult r = check(offset, t_s, ap, false);
  if (r != BusResult::Ok) { value = 0; return r; }
  bool reserved;
  value = read_reg(offset, reserved);
  if (reserved) {
    emit(t_s, "reserved_access", {{"offset", hex(offset)}, {"access", "read"}}, Level::Warn);
    if (cfg_.reserved_access_faults && ap != Aperture::Debug) return BusResult::Reserved;
  }
  return BusResult::Ok;
}

void Port::write_committed(const char* name, uint8_t& r, uint8_t v, uint8_t m, double t_s) {
  const uint8_t allowed = m & cr_;
  const uint8_t blocked = m & ~cr_ & (v ^ r);
  r = (r & ~allowed) | (v & allowed);
  if (blocked)  // [S-1] writes to uncommitted pins are ignored
    emit(t_s, "commit_blocked", {{"register", name}, {"pins", hex(blocked)},
                                 {"hint", "write 0x4C4F434B to GPIOLOCK, then set the GPIOCR bit"}}, Level::Warn);
}

BusResult Port::write(uint32_t offset, uint32_t value, uint32_t mask, double t_s, Aperture ap) {
  offset &= 0xFFC;
  const BusResult r = check(offset, t_s, ap, true);
  if (r != BusResult::Ok) return r;
  const uint8_t v = static_cast<uint8_t>(value);
  const uint8_t m = static_cast<uint8_t>(mask) & pins_;  // byte lane 0 holds the pin bits
  const uint8_t m8 = static_cast<uint8_t>(mask);         // registers with all 8 bits on every port [G-13]
  if (pub_.enabled(Level::Trace))
    pub_.emit(t_s, "register_write", {{"offset", hex(offset)}, {"value", hex(value)}, {"mask", hex(mask)}}, Level::Trace);

  if (offset <= reg::DATA_END) {
    const uint8_t sel = m & ((offset >> 2) & 0xFF);  // masked write [S-1]
    data_ = (data_ & ~sel) | (v & sel);
  } else {
    auto plain = [&](uint8_t& reg8) { reg8 = (reg8 & ~m) | (v & m); };
    auto plain8 = [&](uint8_t& reg8) { reg8 = (reg8 & ~m8) | (v & m8); };
    switch (offset) {
      case reg::DIR: plain(dir_); break;
      case reg::IS: plain(is_); break;
      case reg::IBE: plain(ibe_); break;
      case reg::IEV: plain(iev_); break;
      case reg::IM: plain(im_); break;
      case reg::RIS: case reg::MIS: break;  // read-only
      case reg::ICR: ris_ &= ~(v & m & ~is_); break;  // W1C; level interrupts follow the pin [G-12]
      case reg::AFSEL: write_committed("GPIOAFSEL", afsel_, v, m, t_s); break;
      case reg::DR2R: plain8(dr2r_); dr4r_ &= ~(v & m8); dr8r_ &= ~(v & m8); break;  // [G-2]
      case reg::DR4R: plain8(dr4r_); dr2r_ &= ~(v & m8); dr8r_ &= ~(v & m8); break;
      case reg::DR8R: plain8(dr8r_); dr2r_ &= ~(v & m8); dr4r_ &= ~(v & m8); break;
      case reg::ODR: plain(odr_); break;
      case reg::PUR: write_committed("GPIOPUR", pur_, v, m, t_s); pdr_ &= ~(v & m & cr_); break;  // [G-2]
      case reg::PDR: write_committed("GPIOPDR", pdr_, v, m, t_s); pur_ &= ~(v & m & cr_); break;
      case reg::SLR: plain(slr_); break;
      case reg::DEN: write_committed("GPIODEN", den_, v, m, t_s); break;
      case reg::LOCK: {
        const bool unlock = mask == 0xFFFFFFFFu && value == reg::LOCK_KEY;
        if (locked_ == unlock) emit(t_s, unlock ? "unlock" : "lock", {}, Level::Info);
        locked_ = !unlock;
        break;
      }
      case reg::CR:
        if (locked_) {
          emit(t_s, "cr_write_ignored", {{"value", hex(value)}, {"hint", "GPIOLOCK is locked"}}, Level::Warn);
        } else {
          plain8(cr_);
        }
        break;
      case reg::AMSEL: plain(amsel_); break;
      case reg::PCTL: {
        uint32_t pm = 0;
        for (unsigned p = 0; p < 8; ++p) if (pins_ & (1u << p)) pm |= 0xFu << (4 * p);
        pm &= mask;
        pctl_ = (pctl_ & ~pm) | (value & pm);
        break;
      }
      case reg::ADCCTL: plain(adcctl_); break;
      case reg::DMACTL: plain(dmactl_); break;
      default: {
        bool reserved;
        read_reg(offset, reserved);
        if (reserved) {
          emit(t_s, "reserved_access", {{"offset", hex(offset)}, {"access", "write"}}, Level::Warn);
          if (cfg_.reserved_access_faults && ap != Aperture::Debug) return BusResult::Reserved;
        }
        break;  // ID registers: read-only
      }
    }
  }
  update(t_s);
  return BusResult::Ok;
}

void Port::set_pad(unsigned pin, PadState s, double t_s) {
  if (pin >= 8 || pad_[pin] == s) return;
  pad_[pin] = s;
  if (s == PadState::Conflict && (pins_ >> pin & 1u))
    emit(t_s, "pin_conflict", {{"pin", std::to_string(pin)}, {"drive", to_string(drive_[pin])}}, Level::Warn);
  update(t_s);
}

void Port::set_alt_output(unsigned pin, uint8_t pmc, PadDrive d, double t_s) {
  if (pin >= 8 || pmc > 15 || alt_[pin][pmc] == d) return;
  alt_[pin][pmc] = d;
  update(t_s);
}

void Port::update(double t_s) {
  if (in_update_) return;
  in_update_ = true;
  bool changed = false;

  // 1. What the MCU drives on each pad.
  for (unsigned p = 0; p < 8; ++p) {
    const uint8_t b = 1u << p;
    PadDrive d = PadDrive::HiZ;
    if (pins_ & b) {
      PadDrive strong = PadDrive::HiZ;
      if (den_ & b) {  // DEN is needed for digital output too [G-4]
        if (afsel_ & b) strong = alt_[p][pctl_of(p)];
        else if (dir_ & b) strong = (data_ & b) ? PadDrive::High : PadDrive::Low;
        if (strong != PadDrive::Low && strong != PadDrive::High) strong = PadDrive::HiZ;
        if ((odr_ & b) && strong == PadDrive::High) strong = PadDrive::HiZ;  // open drain
      }
      if (strong != PadDrive::HiZ) d = strong;
      else if (pur_ & b) d = PadDrive::PullUp;      // pulls work without DEN [G-8]
      else if (pdr_ & b) d = PadDrive::PullDown;
    }
    if (d != drive_[p]) {
      drive_[p] = d;
      changed = true;
      emit(t_s, "pin_drive", {{"pin", std::string("P") + cfg_.port + std::to_string(p)}, {"drive", to_string(d)}},
           Level::Info);
    }
  }

  // 2. Digital input (Schmitt trigger output after DEN).
  uint8_t din = 0;
  for (unsigned p = 0; p < 8; ++p) {
    const uint8_t b = 1u << p;
    if (!(pins_ & den_ & b)) continue;
    bool level = false;
    switch (pad_[p]) {
      case PadState::High: level = true; break;
      case PadState::Low: level = false; break;
      case PadState::Floating: level = cfg_.floating_reads_high; break;  // [G-7]
      case PadState::Conflict: level = false; break;                     // same as dt::common::Net
    }
    if (level) din |= b;
  }
  const uint8_t diff = din ^ din_;
  if (diff) {
    const uint8_t rising = diff & din, falling = diff & ~din;
    const uint8_t edge = static_cast<uint8_t>((ibe_ & diff) | (~ibe_ & iev_ & rising) | (~ibe_ & ~iev_ & falling));
    ris_ |= edge & ~is_ & pins_;
    for (unsigned p = 0; p < 8; ++p)
      if (diff & (1u << p))
        emit(t_s, "pin_input", {{"pin", std::string("P") + cfg_.port + std::to_string(p)},
                                {"value", (din >> p) & 1u ? "1" : "0"}}, Level::Debug);
    din_ = din;
    changed = true;
  }
  // 3. Level-sensitive interrupts follow the input continuously [G-12].
  const uint8_t level_hit = static_cast<uint8_t>(~(din_ ^ iev_));
  ris_ = static_cast<uint8_t>(((ris_ & ~is_) | (is_ & level_hit)) & pins_);

  const bool irq_now = irq(), adc_now = adc_trigger(), dma_now = dma_request();
  if (irq_now != irq_prev_) {
    emit(t_s, "irq_change", {{"irq", std::to_string(cfg_.irq)}, {"level", irq_now ? "1" : "0"}, {"mis", hex(mis())}},
         Level::Info);
    changed = true;
  }
  if (adc_now != adc_prev_ || dma_now != dma_prev_) changed = true;
  irq_prev_ = irq_now; adc_prev_ = adc_now; dma_prev_ = dma_now;

  in_update_ = false;
  if (changed && on_change_) on_change_();
}

}  // namespace dt::soc::tm4c123::gpio
