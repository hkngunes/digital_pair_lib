// Core model tests (no SystemC): registers, pads, lock/commit, interrupts.
#include <stdexcept>
#include <vector>

#include "dt/soc/tm4c123/gpio/gpio_core.hpp"
#include "mini_test.hpp"

using namespace dt::soc::tm4c123::gpio;

// A port plus the outside world: ext[pin] is what the board drives on the net.
struct Bench {
  Port port;
  PadDrive ext[8];
  std::vector<dt::obs::Event> ev;
  double t = 0.0;
  explicit Bench(char p) : port(PortConfig::tm4c123(p), std::string("gpio") + p) {
    for (auto& e : ext) e = PadDrive::HiZ;
    dt::obs::Hub::instance().set_level(std::string("gpio") + p, dt::obs::Level::Debug);
    port.set_event_sink([this](const dt::obs::Event& e) { ev.push_back(e); });
    settle();
  }
  void settle() {  // what the Net + delta cycles do in SystemC
    for (int it = 0; it < 4; ++it)
      for (unsigned i = 0; i < 8; ++i) port.set_pad(i, resolve(port.drive(i), ext[i]), t);
  }
  uint32_t rd(uint32_t off) { uint32_t v = 0; CHECK(port.read(off, v, t) == BusResult::Ok); return v; }
  void wr(uint32_t off, uint32_t v) { CHECK(port.write(off, v, 0xFFFFFFFFu, t) == BusResult::Ok); settle(); }
  void set_ext(unsigned pin, PadDrive d) { ext[pin] = d; settle(); }
  int count(const std::string& type) const {
    int n = 0;
    for (auto& e : ev) n += e.type == type;
    return n;
  }
};

constexpr uint32_t DATA_ALL = 0x3FC;

TEST(reset_values_port_f) {
  Bench b('F');
  CHECK_EQ(b.rd(reg::LOCK), 1u);
  CHECK_EQ(b.rd(reg::CR), 0xFEu);     // PF0 locked; board log 2026-12-25 [G-13]
  CHECK_EQ(b.rd(reg::DR2R), 0xFFu);
  CHECK_EQ(b.rd(reg::DEN), 0u);
  CHECK_EQ(b.rd(reg::PCTL), 0u);
  CHECK_EQ(b.rd(0xFE0), 0x61u);       // PeriphID0
  CHECK_EQ(b.rd(0xFFC), 0xB1u);       // PCellID3
  CHECK_EQ(b.port.config().irq, 30);
  CHECK_EQ(b.port.config().apb_base, 0x40025000u);
  CHECK_EQ(b.port.config().ahb_base, 0x4005D000u);
}

TEST(reset_values_port_c_jtag) {
  Bench b('C');
  CHECK_EQ(b.rd(reg::CR), 0xF0u);
  CHECK_EQ(b.rd(reg::AFSEL), 0x0Fu);
  CHECK_EQ(b.rd(reg::DEN), 0x0Fu);
  CHECK_EQ(b.rd(reg::PUR), 0x0Fu);
  CHECK_EQ(b.rd(reg::PCTL), 0x1111u);
  CHECK(b.port.drive(0) == PadDrive::PullUp);  // JTAG not modelled: pins only pulled up
}

TEST(other_ports_reset) {
  Bench a('A'), d('D'), e('E');
  CHECK_EQ(a.rd(reg::CR), 0xFFu);
  CHECK_EQ(a.rd(reg::PCTL), 0x00222211u);
  CHECK_EQ(d.rd(reg::CR), 0x7Fu);
  CHECK_EQ(e.rd(reg::DR2R), 0xFFu);   // [G-13]
  CHECK_EQ(e.rd(reg::CR), 0xFFu);
  bool threw = false;
  try { PortConfig::tm4c123('G'); } catch (const std::invalid_argument&) { threw = true; }
  CHECK(threw);
}

TEST(output_and_masked_data) {
  Bench b('F');
  b.wr(reg::DIR, 0x0E);
  b.wr(reg::DEN, 0x0E);
  b.wr(DATA_ALL, 0x02);  // red on
  CHECK(b.port.drive(1) == PadDrive::High);
  CHECK(b.port.drive(2) == PadDrive::Low);
  // Masked write: address bit (2+3)=bit 5 -> only PF3 (green) changes
  b.wr(reg::DATA + (0x08 << 2), 0xFF);
  CHECK(b.port.drive(3) == PadDrive::High);
  CHECK(b.port.drive(1) == PadDrive::High);  // untouched
  // Masked read returns only the selected bits
  CHECK_EQ(b.rd(reg::DATA + (0x02 << 2)), 0x02u);
  CHECK_EQ(b.rd(reg::DATA + (0x04 << 2)), 0x00u);
  CHECK_EQ(b.rd(DATA_ALL), 0x0Au);
  CHECK_EQ(b.rd(reg::DATA), 0u);  // offset 0 selects nothing
  // Unimplemented pins PF5..7 stay 0
  b.wr(reg::DIR, 0xFF);
  CHECK_EQ(b.rd(reg::DIR), 0x1Fu);
  CHECK(b.count("pin_drive") >= 2);
}

TEST(den_required_for_output_and_input) {
  Bench b('F');
  b.wr(reg::DIR, 0x02);
  b.wr(DATA_ALL, 0x02);
  CHECK(b.port.drive(1) == PadDrive::HiZ);   // DEN=0: pin not driven [G-4]
  b.wr(reg::DEN, 0x02);
  CHECK(b.port.drive(1) == PadDrive::High);
  b.set_ext(4, PadDrive::High);
  CHECK_EQ(b.rd(DATA_ALL) & 0x10u, 0u);      // PF4 input without DEN reads 0
  b.wr(reg::DEN, 0x12);
  CHECK_EQ(b.rd(DATA_ALL) & 0x10u, 0x10u);
}

TEST(pull_up_and_button) {
  Bench b('F');
  b.wr(reg::PUR, 0x10);
  b.wr(reg::DEN, 0x10);
  CHECK(b.port.drive(4) == PadDrive::PullUp);
  CHECK_EQ(b.rd(DATA_ALL), 0x10u);             // released -> 1
  b.set_ext(4, PadDrive::Low);                 // pressed
  CHECK_EQ(b.rd(DATA_ALL), 0x00u);
  b.wr(reg::PDR, 0x10);                        // PDR clears PUR [G-2]
  CHECK_EQ(b.rd(reg::PUR), 0u);
  CHECK_EQ(b.rd(reg::PDR), 0x10u);
  b.wr(reg::PUR, 0x10);
  CHECK_EQ(b.rd(reg::PDR), 0u);
}

TEST(drive_strength_mutual_exclusion) {
  Bench b('A');
  b.wr(reg::DR8R, 0x01);
  CHECK_EQ(b.rd(reg::DR2R), 0xFEu);
  CHECK_EQ(b.rd(reg::DR8R), 0x01u);
  b.wr(reg::DR4R, 0x01);
  CHECK_EQ(b.rd(reg::DR8R), 0x00u);
  CHECK_EQ(b.rd(reg::DR4R), 0x01u);
}

TEST(open_drain) {
  Bench b('B');
  b.wr(reg::DIR, 0x01);
  b.wr(reg::DEN, 0x01);
  b.wr(reg::ODR, 0x01);
  b.wr(DATA_ALL, 0x01);
  CHECK(b.port.drive(0) == PadDrive::HiZ);
  b.wr(DATA_ALL, 0x00);
  CHECK(b.port.drive(0) == PadDrive::Low);
}

TEST(lock_and_commit_pf0) {
  Bench b('F');
  // SW2 setup without unlocking: PUR and DEN writes to PF0 are ignored
  b.wr(reg::PUR, 0x11);
  b.wr(reg::DEN, 0x11);
  CHECK_EQ(b.rd(reg::PUR), 0x10u);
  CHECK_EQ(b.rd(reg::DEN), 0x10u);
  CHECK(b.count("commit_blocked") == 2);
  // CR write while locked is ignored
  b.wr(reg::CR, 0x1F);
  CHECK_EQ(b.rd(reg::CR), 0xFEu);   // [G-13]
  // Unlock, commit PF0, configure
  b.wr(reg::LOCK, reg::LOCK_KEY);
  CHECK_EQ(b.rd(reg::LOCK), 0u);
  b.wr(reg::CR, 0x01);           // only PF0 committed now (others 0)
  b.wr(reg::PUR, 0x11);
  b.wr(reg::DEN, 0x11);
  CHECK_EQ(b.rd(reg::PUR), 0x11u);
  CHECK_EQ(b.rd(reg::DEN), 0x11u);
  // Relock with any other value; CR keeps its value
  b.wr(reg::LOCK, 0);
  CHECK_EQ(b.rd(reg::LOCK), 1u);
  CHECK_EQ(b.rd(reg::CR), 0x01u);
  // Narrow write of the key does not unlock
  CHECK(b.port.write(reg::LOCK, reg::LOCK_KEY, 0xFF, b.t) == BusResult::Ok);
  CHECK_EQ(b.rd(reg::LOCK), 1u);
  // DIR and DATA are not commit-protected
  b.wr(reg::DIR, 0x01);
  CHECK_EQ(b.rd(reg::DIR), 0x01u);
  CHECK(b.count("unlock") == 1);
}

TEST(edge_interrupt_falling) {
  Bench b('F');
  b.wr(reg::PUR, 0x10);
  b.wr(reg::DEN, 0x10);
  b.wr(reg::IS, 0x00);
  b.wr(reg::IBE, 0x00);
  b.wr(reg::IEV, 0x00);   // falling edge
  b.wr(reg::ICR, 0x10);
  b.wr(reg::IM, 0x10);
  CHECK(!b.port.irq());
  b.set_ext(4, PadDrive::Low);   // press
  CHECK(b.port.irq());
  CHECK_EQ(b.rd(reg::RIS), 0x10u);
  CHECK_EQ(b.rd(reg::MIS), 0x10u);
  b.set_ext(4, PadDrive::HiZ);   // release: rising edge does nothing
  CHECK(b.port.irq());
  b.wr(reg::ICR, 0x10);
  CHECK(!b.port.irq());
  CHECK_EQ(b.rd(reg::RIS), 0u);
  CHECK(b.count("irq_change") == 2);
}

TEST(edge_interrupt_both_and_rising_and_mask) {
  Bench b('B');
  b.wr(reg::DEN, 0x03);
  b.wr(reg::IBE, 0x01);   // PB0 both edges
  b.wr(reg::IEV, 0x02);   // PB1 rising
  b.set_ext(0, PadDrive::High);
  b.set_ext(1, PadDrive::High);
  CHECK_EQ(b.rd(reg::RIS), 0x03u);
  CHECK(!b.port.irq());           // masked
  CHECK_EQ(b.rd(reg::MIS), 0u);
  b.wr(reg::ICR, 0x03);
  b.set_ext(0, PadDrive::Low);
  b.set_ext(1, PadDrive::Low);
  CHECK_EQ(b.rd(reg::RIS), 0x01u);  // PB0 falling counts, PB1 falling does not
  b.wr(reg::IM, 0x01);
  CHECK(b.port.irq());
}

TEST(level_interrupt) {
  Bench b('D');
  b.wr(reg::DEN, 0x04);
  b.wr(reg::IS, 0x04);
  b.wr(reg::IEV, 0x04);   // high level
  b.wr(reg::IM, 0x04);
  b.set_ext(2, PadDrive::Low);
  CHECK(!b.port.irq());
  b.set_ext(2, PadDrive::High);
  CHECK(b.port.irq());
  b.wr(reg::ICR, 0x04);   // no effect while the level is present [G-12]
  CHECK(b.port.irq());
  b.set_ext(2, PadDrive::Low);
  CHECK(!b.port.irq());
}

TEST(adc_and_dma_trigger) {
  Bench b('E');
  b.wr(reg::DEN, 0x01);
  b.wr(reg::IEV, 0x01);
  b.wr(reg::ADCCTL, 0x01);
  b.set_ext(0, PadDrive::High);
  CHECK(b.port.adc_trigger());
  CHECK(!b.port.dma_request());
  CHECK(!b.port.irq());
}

TEST(alternate_function_output) {
  Bench b('A');
  b.wr(reg::AFSEL, 0x02);
  b.wr(reg::DEN, 0x02);
  b.wr(reg::PCTL, 0x00000010);   // PA1 = U0TX (1)
  b.port.set_alt_output(1, 1, PadDrive::High, 0);
  b.port.set_alt_output(1, 2, PadDrive::Low, 0);  // another function, not selected
  CHECK(b.port.drive(1) == PadDrive::High);
  b.port.set_alt_output(1, 1, PadDrive::Low, 0);
  CHECK(b.port.drive(1) == PadDrive::Low);
  b.wr(reg::AFSEL, 0x00);
  CHECK(b.port.drive(1) == PadDrive::HiZ);        // back to GPIO input
}

TEST(conflict_and_floating) {
  Bench b('B');
  b.wr(reg::DIR, 0x01);
  b.wr(reg::DEN, 0x03);
  b.wr(DATA_ALL, 0x01);
  b.set_ext(0, PadDrive::Low);
  CHECK(b.port.pad(0) == PadState::Conflict);
  CHECK(b.count("pin_conflict") >= 1);
  CHECK_EQ(b.rd(DATA_ALL) & 1u, 1u);   // output reads the data register [G-4]
  CHECK(b.port.pad(1) == PadState::Floating);
  CHECK_EQ(b.rd(DATA_ALL) & 2u, 0u);   // floating reads 0 by default [G-7]
}

TEST(bus_gating) {
  Bench b('F');
  uint32_t v;
  b.port.set_clock_enabled(false);
  CHECK(b.port.read(reg::DIR, v, 0) == BusResult::ClockGated);
  CHECK(b.port.write(reg::DIR, 1, 0xFFFFFFFFu, 0) == BusResult::ClockGated);
  CHECK(b.port.read(reg::DIR, v, 0, Aperture::Debug) == BusResult::Ok);
  b.port.set_clock_enabled(true);
  CHECK(b.port.read(reg::DIR, v, 0, Aperture::Ahb) == BusResult::WrongAperture);
  b.port.set_ahb_selected(true);
  CHECK(b.port.read(reg::DIR, v, 0, Aperture::Ahb) == BusResult::Ok);
  CHECK(b.port.read(reg::DIR, v, 0, Aperture::Apb) == BusResult::WrongAperture);
  CHECK(b.count("bus_error") == 4);
}

TEST(reserved_offsets) {
  Bench b('F');
  CHECK_EQ(b.rd(0x600), 0u);  // RAZ/WI by default [G-10]
  CHECK(b.count("reserved_access") == 1);
  PortConfig c = PortConfig::tm4c123('F');
  c.reserved_access_faults = true;
  Port p(c);
  uint32_t v;
  CHECK(p.read(0x600, v, 0) == BusResult::Reserved);
  CHECK(p.write(0x538, 1, 0xFFFFFFFFu, 0) == BusResult::Reserved);  // TM4C129-only register
}

int main() { return mt::run_all(); }
