// SPDX-License-Identifier: Apache-2.0
// c2000_common tests: a minimal device built on DeviceBase (memory table, frame table,
// storage frames, flash rules, boot frame, time loop with a CPU timer) and GPIO with a
// device-chosen pin count. The full F28379D behaviour is tested in soc/f28379d/tests.
#include <cstdio>
#include <string>
#include <vector>

#include "dt/soc/c2000/device_base.hpp"
#include "dt/soc/c2000/gpio.hpp"

using namespace dt::soc::c2000;

static int g_fail = 0, g_pass = 0;
#define CHECK(c)                                                              \
  do {                                                                        \
    if (c) ++g_pass;                                                          \
    else { ++g_fail; std::printf("  FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); } \
  } while (0)

// Tiny device: RAM 0x0000-0x07FF, ROM 0x3F8000 (vectors), flash 0x080000 (2 sectors),
// CPU timer 0 at 0x0C00 (interrupt counted), one storage frame at 0x6000.
class MiniDevice : public DeviceBase {
 public:
  explicit MiniDevice(const CommonConfig& c) : DeviceBase(c, info()), timer_(0) {
    add_ram("ram", 0x0000, 0x800);
    rom_ = &add_rom("rom", 0x3F8000, 0x8000);
    (*rom_)[0x3FF000 - 0x3F8000] = 0x6F00;   // SB $,UNC
    add_frame(0x0C00, 8, &timer_);
    store_ = add_storage(0x6000, 0x10, "spare");
    timer_.on_interrupt = [this] { ++timer_irqs; };
    add_timed(&timer_);
  }
  CpuTimer& timer() { return timer_; }
  StorageFrame* store() { return store_; }
  int timer_irqs = 0;
  int resets = 0;

 protected:
  void reset_hw() override {
    timer_.reset();
    timer_.set_clock_hz(100e6);
    cycle_ps_ = 10000.0;   // 100 MHz
    ++resets;
  }

 private:
  static DeviceInfo info() {
    DeviceInfo i;
    i.event_source = "mini";
    i.state_name = "mini_flash";
    i.state_format = "dt-mini-flash-1";
    i.flash_base = 0x080000;
    i.flash_size = 0x4000;
    i.sectors = {{'A', 0x080000, 0x2000}, {'B', 0x082000, 0x2000}};
    i.default_isr = 0x3FF000;
    return i;
  }
  CpuTimer timer_;
  StorageFrame* store_ = nullptr;
  std::vector<uint16_t>* rom_ = nullptr;
};

static void test_device_base() {
  std::printf("device base\n");
  CommonConfig cfg;
  cfg.boot = "flash";
  cfg.persist_flash = false;
  MiniDevice d(cfg);
  std::vector<std::string> ev;
  d.set_event_sink([&](const dt::obs::Event& e) { ev.push_back(e.source + ":" + e.type); });

  // Image outside flash is refused with the device's flash range in the message.
  Image ram_only;
  ram_only.chunks.push_back(Chunk{0x0100, {1, 2, 3}, ".data"});
  std::string err;
  CHECK(!d.load_image(ram_only, &err));
  CHECK(err.find("0x080000-0x083FFF") != std::string::npos);

  // Program: SB $,UNC at the flash entry (busy loop), so time runs and the timer ticks.
  Image img;
  img.chunks.push_back(Chunk{0x080000, {0x6F00}, ".text"});
  CHECK(d.load_image(img, &err));
  d.reset("test");
  CHECK(d.resets == 1);
  CHECK(d.cpu().regs().pc == 0x080000);

  // RAM, flash (CPU store ignored), ROM (write ignored), debugger poke.
  d.poke(0x0010, 0x1234);
  CHECK(d.peek(0x0010) == 0x1234);
  dt::cpu::c28x::Access data{dt::cpu::c28x::AccessKind::Data, 0, false};
  CHECK(d.write16(0x080001, 0x0000, data));
  CHECK(d.peek(0x080001) == 0xFFFF);
  CHECK(d.write16(0x3F8000, 0x0000, data));
  CHECK(d.peek(0x3F8000) == 0xFFFF);
  uint16_t v = 0;
  CHECK(!d.read16(0x200000, v, data));   // nothing there: bus error

  // Flash NOR rules and sector erase.
  const uint16_t w = 0x00FF;
  d.flash_program(0x082000, &w, 1);
  CHECK(d.peek(0x082000) == 0x00FF);
  const uint16_t w2 = 0xFF00;
  d.flash_program(0x082000, &w2, 1);   // only clears bits
  CHECK(d.peek(0x082000) == 0x0000);
  CHECK(d.flash_erase_sector(0x082001));
  CHECK(d.peek(0x082000) == 0xFFFF);
  CHECK(!d.flash_erase_sector(0x090000));

  // Storage frame: writes read back, first access reported once.
  CHECK(d.write16(0x6003, 0xBEEF, data));
  CHECK(d.read16(0x6003, v, data) && v == 0xBEEF);
  int unmodelled = 0;
  for (auto& e : ev) unmodelled += e == "mini:unmodelled_peripheral";
  CHECK(unmodelled == 1);

  // Time loop: timer 0 with PRD = 999 at 100 MHz -> one interrupt every 10 us.
  CHECK(d.write16(0x0C02, 999, data));      // PRD low
  CHECK(d.write16(0x0C03, 0, data));        // PRD high
  CHECK(d.write16(0x0C04, 0x4020, data));   // TCR: TIE, TRB (reload), running
  const uint64_t ran = d.run_for(105 * 1000000ull);   // 105 us
  CHECK(ran >= 105 * 1000000ull);
  CHECK(d.timer_irqs >= 9 && d.timer_irqs <= 11);
  bool boot_seen = false;
  for (auto& e : ev) boot_seen |= e == "mini:boot";
  CHECK(boot_seen);
}

static void test_gpio_pins() {
  std::printf("gpio pin count\n");
  Gpio g(40);   // two ports (A, B), pins 32..39 on B
  CHECK(g.ports() == 2);
  CHECK(g.data_words() == 16);
  std::vector<unsigned> out;
  g.on_output = [&](unsigned pin, bool) { out.push_back(pin); };
  g.ctrl_write(0x40 + 0x0A, 0x0001);   // GPBDIR bit 0 -> pin 32 output
  g.data_write(8 + 2, 0x0001);         // GPBSET
  CHECK(g.level(32));
  CHECK(out.size() == 1 && out[0] == 32);
  g.set_input(39, true);
  CHECK(g.level(39));
  CHECK((g.data_read(8 + 0) >> 7 & 1) == 1);
  g.set_input(40, true);               // beyond the pin count: ignored
  CHECK(!g.level(40));
  CHECK(g.data_read(16) == 0);         // port C does not exist
}

int main() {
  test_device_base();
  test_gpio_pins();
  std::printf("\n%d passed, %d failed\n", g_pass, g_fail);
  return g_fail ? 1 : 0;
}
