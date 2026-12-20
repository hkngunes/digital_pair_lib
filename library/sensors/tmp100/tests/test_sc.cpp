// SPDX-License-Identifier: Apache-2.0
// TMP100 SystemC scenarios over the I2C line. The firmware thread drives the TM4C123
// I2C0 module through its registers, in the order TivaWare's I2CMaster* calls would:
//   I2C0 master -> I2cBus -> TMP100 "room" (0x48, comparator mode, temp_in port)
//                         -> TMP100 "board" (0x4A, interrupt mode, set_temperature hook)
//                         -> generic register slave 0x50 (shares the line)
//   1. power-up: 0 degC before the first conversion, 25 degC after it
//   2. 12-bit resolution, temperature from the temp_in analog port, negative value
//   3. THIGH/TLOW, interrupt mode, SMBus alert response, alert cleared
//   4. comparator state in the OS/ALERT bit, shutdown + one-shot
//   5. address NACK; the register slave still answers next to the sensors
#include <systemc>
#include <tlm>
#include <tlm_utils/simple_initiator_socket.h>

#include <string>
#include <vector>

#include "dt/common/bus.hpp"
#include "dt/i2c/i2c_bus.hpp"
#include "dt/i2c/i2c_mem_slave.hpp"
#include "dt/sensors/tmp100/tmp100_sc.hpp"
#include "dt/soc/tm4c123/i2c/i2c_sc.hpp"
#include "mini_test.hpp"

using namespace sc_core;
using namespace dt::soc::tm4c123::i2c;
namespace tmp = dt::sensors::tmp100;

struct Mmio : sc_module {
  tlm_utils::simple_initiator_socket<Mmio> sock;
  explicit Mmio(sc_module_name n) : sc_module(n), sock("sock") {}
  uint32_t rd(uint32_t off) {
    unsigned char b[4] = {};
    access(tlm::TLM_READ_COMMAND, off, b);
    return static_cast<uint32_t>(dt::common::load_le(b, 4));
  }
  void wr(uint32_t off, uint32_t v) {
    unsigned char b[4];
    dt::common::store_le(b, 4, v);
    access(tlm::TLM_WRITE_COMMAND, off, b);
  }
  void access(tlm::tlm_command c, uint32_t off, unsigned char* b) {
    tlm::tlm_generic_payload gp;
    dt::common::make_access(gp, c, off, b, 4);
    sc_time d(10, SC_NS);
    sock->b_transport(gp, d);
    wait(d);
  }
  uint32_t ctl(uint32_t cmd) {
    wr(I2CMCS, cmd);
    uint32_t s;
    while ((s = rd(I2CMCS)) & MCS_BUSY) wait(2, SC_US);
    return s & (MCS_ERROR | MCS_ADRACK | MCS_DATACK | MCS_ARBLST | MCS_CLKTO);
  }
  // TMP100 access the way a driver does it: pointer write, then repeated START and read.
  uint32_t write_reg(uint8_t addr, uint8_t ptr, std::vector<uint8_t> data) {
    wr(I2CMSA, addr << 1);
    wr(I2CMDR, ptr);
    uint32_t err = ctl(data.empty() ? 0x7 : 0x3);          // SINGLE_SEND or BURST_SEND_START
    for (size_t i = 0; i < data.size(); ++i) {
      wr(I2CMDR, data[i]);
      err |= ctl(i + 1 == data.size() ? 0x5 : 0x1);        // BURST_SEND_FINISH / _CONT
    }
    return err;
  }
  std::vector<uint8_t> read_reg(uint8_t addr, uint8_t ptr, unsigned n) {
    wr(I2CMSA, addr << 1);
    wr(I2CMDR, ptr);
    CHECK_EQ(ctl(0x3), 0u);                                // START + pointer, no STOP
    wr(I2CMSA, (addr << 1) | MSA_RS);
    std::vector<uint8_t> v;
    if (n == 1) {
      CHECK_EQ(ctl(0x7), 0u);                              // SINGLE_RECEIVE (repeated START)
      v.push_back(static_cast<uint8_t>(rd(I2CMDR)));
      return v;
    }
    CHECK_EQ(ctl(0xB), 0u);                                // BURST_RECEIVE_START
    v.push_back(static_cast<uint8_t>(rd(I2CMDR)));
    for (unsigned i = 1; i < n; ++i) {
      CHECK_EQ(ctl(i + 1 == n ? 0x5 : 0x9), 0u);           // BURST_RECEIVE_FINISH / _CONT
      v.push_back(static_cast<uint8_t>(rd(I2CMDR)));
    }
    return v;
  }
  uint16_t read16(uint8_t addr, uint8_t ptr) {
    auto v = read_reg(addr, ptr, 2);
    return static_cast<uint16_t>((v[0] << 8) | v[1]);
  }
};

static tmp::Params room_params() {
  tmp::Params p;   // ADD1 = ADD0 = GND -> 0x48, 25 degC
  return p;
}
static tmp::Params board_params() {
  tmp::Params p;
  p.core.add0 = tmp::Pin::High;   // 0x4A
  p.temp_c = 40.0;
  return p;
}
static dt::i2c::I2cMemSlave::Params mem_params() {
  dt::i2c::I2cMemSlave::Params p;
  p.address = 0x50;
  return p;
}

struct Bench : sc_module {
  Mmio cpu{"cpu"};
  I2c i2c0{"i2c0"};
  dt::i2c::I2cBus bus{"bus"};
  tmp::Tmp100 room, board;
  dt::i2c::I2cMemSlave eeprom;
  sc_signal<bool> busy{"busy"};
  sc_signal<double> room_temp{"room_temp"};
  std::vector<std::pair<double, std::string>> events;

  SC_HAS_PROCESS(Bench);
  explicit Bench(sc_module_name n)
      : sc_module(n), room("room", room_params()), board("board", board_params()), eeprom("eeprom", mem_params()) {
    cpu.sock.bind(i2c0.bus);
    i2c0.i2c.bind(bus.masters);
    bus.slaves.bind(room.i2c);
    bus.slaves.bind(board.i2c);
    bus.slaves.bind(eeprom.i2c);
    bus.busy.bind(busy);
    i2c0.bus_busy.bind(busy);
    room.temp_in.bind(room_temp);
    dt::obs::Hub::instance().set_level("room", dt::obs::Level::Debug);
    dt::obs::Hub::instance().set_level("board", dt::obs::Level::Debug);
    auto sink = [this](const dt::obs::Event& e) { events.emplace_back(e.time_s, e.source + ":" + e.type); };
    room.set_event_sink(sink);
    board.set_event_sink(sink);
    SC_THREAD(firmware);
  }
  bool saw(const std::string& s) const {
    for (auto& e : events) if (e.second == s) return true;
    return false;
  }

  void firmware() {
    wait(1, SC_US);
    cpu.wr(I2CMCR, MCR_MFE);   // I2CMasterInitExpClk(base, 16 MHz, false): 100 kHz
    cpu.wr(I2CMTPR, 7);

    // --- 1. power-up
    CHECK_EQ(cpu.read16(0x48, 0), 0x0000u);        // no conversion yet
    wait(45, SC_MS);
    CHECK_EQ(cpu.read16(0x48, 0), 0x1900u);        // 25 degC, 9 bit
    CHECK_EQ(cpu.read16(0x4A, 0), 0x2800u);        // 40 degC
    CHECK_EQ(cpu.read_reg(0x48, 1, 1)[0], 0x80u);  // configuration after reset
    std::printf("  scenario 1 (power-up read) done at %s\n", sc_time_stamp().to_string().c_str());

    // --- 2. 12 bit, temperature from the temp_in port
    CHECK_EQ(cpu.write_reg(0x48, 1, {0x60}), 0u);
    room_temp.write(-10.0625);
    wait(700, SC_MS);                               // finish the 9-bit one, then one 12-bit (320 ms)
    CHECK_EQ(cpu.read16(0x48, 0), 0xF5F0u);        // -10.0625 degC
    // the pointer is kept: a plain read returns the temperature again
    cpu.wr(I2CMSA, (0x48 << 1) | MSA_RS);
    CHECK_EQ(cpu.ctl(0xB), 0u);
    CHECK_EQ(cpu.rd(I2CMDR), 0xF5u);
    CHECK_EQ(cpu.ctl(0x5), 0u);
    CHECK_EQ(cpu.rd(I2CMDR), 0xF0u);
    // conversions keep running without bus traffic (component thread), on time
    const auto n0 = room.core().conversions();
    wait(1, SC_SEC);
    CHECK(room.core().conversions() >= n0 + 3 && room.core().conversions() <= n0 + 4);   // 320 ms each
    std::printf("  scenario 2 (12 bit, temp_in) done at %s\n", sc_time_stamp().to_string().c_str());

    // --- 3. limits + interrupt mode on the board sensor
    CHECK_EQ(cpu.write_reg(0x4A, 3, {0x32, 0x00}), 0u);   // THIGH 50
    CHECK_EQ(cpu.write_reg(0x4A, 2, {0x2D, 0x00}), 0u);   // TLOW 45
    CHECK_EQ(cpu.read16(0x4A, 3), 0x3200u);
    CHECK_EQ(cpu.write_reg(0x4A, 1, {tmp::CFG_TM | (1u << tmp::CFG_F_SHIFT)}), 0u);   // TM=1, 2 faults
    const auto c0 = board.core().conversions();
    board.set_temperature(55.0);
    while (board.core().conversions() < c0 + 1) wait(1, SC_MS);
    CHECK(!board.alert_active());                   // one fault so far
    while (board.core().conversions() < c0 + 2) wait(1, SC_MS);
    CHECK(board.alert_active());
    CHECK(saw("board:alert"));
    // SMBus alert response: I2CMasterSlaveAddrSet(0x0C, read) + SINGLE_RECEIVE
    cpu.wr(I2CMSA, (0x0C << 1) | MSA_RS);
    CHECK_EQ(cpu.ctl(0x7), 0u);
    CHECK_EQ(cpu.rd(I2CMDR), (0x4Au << 1) | 0u);    // THIGH alert: LSB 0
    CHECK(!board.alert_active());
    // nobody else has an alert: the response address is NACKed now
    CHECK_EQ(cpu.ctl(0x7), MCS_ERROR | MCS_ADRACK);
    std::printf("  scenario 3 (interrupt mode, alert response) done at %s\n", sc_time_stamp().to_string().c_str());

    // --- 4. comparator state in OS/ALERT, shutdown and one-shot (room sensor, 9 bit)
    CHECK_EQ(cpu.write_reg(0x48, 1, {0x00}), 0u);
    room_temp.write(90.0);
    wait(700, SC_MS);                               // the 12-bit one ends, then 9-bit ones
    CHECK(room.alert_active());
    CHECK_EQ(cpu.read_reg(0x48, 1, 1)[0] & tmp::CFG_OS, 0);
    CHECK_EQ(cpu.write_reg(0x48, 1, {tmp::CFG_SD}), 0u);
    wait(50, SC_MS);
    CHECK(!room.core().converting());
    const auto n1 = room.core().conversions();
    room_temp.write(30.0);
    wait(500, SC_MS);
    CHECK_EQ(room.core().conversions(), n1);        // shut down
    CHECK_EQ(cpu.write_reg(0x48, 1, {tmp::CFG_SD | tmp::CFG_OS}), 0u);   // one-shot
    wait(45, SC_MS);
    CHECK_EQ(room.core().conversions(), n1 + 1);
    CHECK_EQ(cpu.read16(0x48, 0), 0x1E00u);        // 30 degC
    CHECK(room.core().shutdown());
    std::printf("  scenario 4 (comparator, shutdown, one-shot) done at %s\n", sc_time_stamp().to_string().c_str());

    // --- 5. address NACK; the other slave on the line still works
    CHECK_EQ(cpu.write_reg(0x4C, 0, {}), MCS_ERROR | MCS_ADRACK);
    CHECK_EQ(cpu.write_reg(0x50, 0x10, {0xA5}), 0u);
    CHECK_EQ(eeprom.mem()[0x10], 0xA5u);
    CHECK(!busy.read());
    std::printf("  scenario 5 (NACK, shared line) done at %s\n", sc_time_stamp().to_string().c_str());
    done = true;
    sc_stop();
  }
  bool done = false;
};

int sc_main(int, char*[]) {
  Bench b("bench");
  sc_start(10, SC_SEC);
  CHECK(b.done);
  return mt::run_all_already_run();
}
