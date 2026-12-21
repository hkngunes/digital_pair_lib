// SPDX-License-Identifier: Apache-2.0
// MT25QL256 core tests: commands are sent bit by bit through select/shift/deselect, the way
// the SystemC wrapper does it.
#include <cstdio>
#include <map>
#include <string>
#include <vector>

#include "dt/memory/mt25ql256/mt25ql256_core.hpp"
#include "mini_test.hpp"

using namespace dt::memory::mt25ql256;
using Bytes = std::vector<uint8_t>;

namespace {

struct Seg {
  Bytes d;
  unsigned lanes = 1;
  bool dtr = false;
};

// One S#-low period made of several parts; returns what came back for each part.
std::vector<Bytes> frame(Core& c, std::vector<Seg> segs, double t, double sclk = 0.0) {
  c.select(t);
  std::vector<Bytes> out;
  for (auto& s : segs) {
    c.shift(s.d.data(), static_cast<unsigned>(s.d.size() * 8), s.lanes, s.dtr, sclk, t);
    out.push_back(s.d);
  }
  c.deselect(t);
  return out;
}

Bytes cat(Bytes a, const Bytes& b) {
  a.insert(a.end(), b.begin(), b.end());
  return a;
}
Bytes addr3(uint32_t a) { return {uint8_t(a >> 16), uint8_t(a >> 8), uint8_t(a)}; }
Bytes addr4(uint32_t a) { return {uint8_t(a >> 24), uint8_t(a >> 16), uint8_t(a >> 8), uint8_t(a)}; }
Bytes zeros(size_t n) { return Bytes(n, 0x00); }

// Single-lane helpers (extended SPI).
uint8_t rdsr(Core& c, double t) { return c.transfer({0x05, 0}, t)[1]; }
uint8_t rdfsr(Core& c, double t) { return c.transfer({0x70, 0}, t)[1]; }
void wren(Core& c, double t) { c.transfer({0x06}, t); }
Bytes read(Core& c, uint32_t a, size_t n, double t) {
  Bytes r = c.transfer(cat(cat({0x03}, addr3(a)), zeros(n)), t);
  return Bytes(r.begin() + 4, r.end());
}
void program(Core& c, uint32_t a, const Bytes& d, double t) {
  wren(c, t);
  c.transfer(cat(cat({0x02}, addr3(a)), d), t);
}

struct Events {
  std::vector<dt::obs::Event> all;
  explicit Events(Core& c) {
    dt::obs::Hub::instance().set_level("mt25ql256", dt::obs::Level::Trace);
    c.publisher().set_local_sink([this](const dt::obs::Event& e) { all.push_back(e); });
  }
  int count(const std::string& type) const {
    int n = 0;
    for (auto& e : all) n += e.type == type;
    return n;
  }
  std::string last(const std::string& type, const std::string& key) const {
    for (auto it = all.rbegin(); it != all.rend(); ++it)
      if (it->type == type) {
        auto f = it->data.find(key);
        return f == it->data.end() ? "" : f->second;
      }
    return "";
  }
};

Config instant() {
  Config c;
  c.timing = Timing::Instant;
  return c;
}

}  // namespace

TEST(read_id_and_power_up_registers) {
  Config cfg;
  for (int i = 0; i < 14; ++i) cfg.uid[i] = static_cast<uint8_t>(0xA0 + i);
  Core c(cfg);
  Bytes id = c.transfer(cat({0x9F}, zeros(21)), 0);
  const Bytes want = {0x20, 0xBA, 0x19, 0x10, 0x44, 0x00};
  for (int i = 0; i < 6; ++i) CHECK_EQ(id[1 + i], want[i]);
  CHECK_EQ(id[7], 0xA0);
  CHECK_EQ(id[20], 0xAD);
  CHECK_EQ(id[21], 0x00);  // past byte 20 [F-3]
  CHECK_EQ(c.transfer(cat({0x9E}, zeros(3)), 0)[3], 0x19);
  CHECK_EQ(rdsr(c, 0), 0x00);
  CHECK_EQ(rdfsr(c, 0), 0x80);
  Bytes nv = c.transfer({0xB5, 0, 0}, 0);
  CHECK_EQ(nv[1], 0xFF);
  CHECK_EQ(nv[2], 0xFF);
  CHECK_EQ(c.transfer({0x85, 0}, 0)[1], 0xFB);
  CHECK_EQ(c.transfer({0x65, 0}, 0)[1], 0xFF);  // [DS Table 10] all defaults 1
  CHECK_EQ(c.transfer({0xC8, 0}, 0)[1], 0x00);
  CHECK(c.protocol() == Protocol::Extended);
  // single lane: bits the device does not drive read 1 (opcode echo)
  CHECK_EQ(id[0], 0xFF);
}

TEST(erased_array_and_continuous_read_wraps_to_zero) {
  Core c(instant());
  CHECK_EQ(read(c, 0x123456, 4, 0)[3], 0xFF);
  c.poke(0, Bytes{0x11, 0x22}.data(), 2);
  // [DS] after the last byte the READ continues at 0
  Bytes r = read(c, 0xFFFFFF, 3, 0);  // EAR = 0: last byte of the lower 128 Mb
  CHECK_EQ(r[0], 0xFF);
  CHECK_EQ(r[1], 0xFF);  // 0x1000000 (continues across the segment boundary [DS])
  c.transfer(cat(cat({0x13}, addr4(kSizeBytes - 1)), zeros(3)), 0);
  Bytes r4 = c.transfer(cat(cat({0x13}, addr4(kSizeBytes - 1)), zeros(3)), 0);
  CHECK_EQ(r4[5], 0xFF);
  CHECK_EQ(r4[6], 0x11);
  CHECK_EQ(r4[7], 0x22);
}

TEST(page_program_needs_wel_and_takes_tpp) {
  Core c;  // typical timing: tPP 0.12 ms [DM]
  Events ev(c);
  c.transfer(cat(cat({0x02}, addr3(0x100)), Bytes{0x12}), 0);  // no WREN
  CHECK_EQ(ev.count("write_enable_missing"), 1);
  CHECK_EQ(read(c, 0x100, 1, 0)[0], 0xFF);
  program(c, 0x100, {0x12, 0x34, 0xF0}, 1e-3);
  CHECK_EQ(rdsr(c, 1e-3) & 0x03, 0x03);  // WIP and WEL
  CHECK_EQ(rdfsr(c, 1e-3) & 0x80, 0x00);
  read(c, 0x100, 1, 1.05e-3);  // array read while busy is not decoded
  CHECK(ev.last("command_ignored", "reason") == "busy");
  CHECK_EQ(rdsr(c, 1.2e-3), 0x00);  // done, WEL cleared
  CHECK_EQ(rdfsr(c, 1.2e-3), 0x80);
  Bytes r = read(c, 0x100, 3, 1.3e-3);
  CHECK_EQ(r[0], 0x12);
  CHECK_EQ(r[1], 0x34);
  CHECK_EQ(r[2], 0xF0);
  program(c, 0x100, {0xF0}, 2e-3);  // NOR: 0x12 & 0xF0
  CHECK_EQ(read(c, 0x100, 1, 3e-3)[0], 0x10);
  CHECK_EQ(c.programs_done(), 2u);
}

TEST(page_program_wraps_inside_the_page_and_keeps_last_256) {
  Core c(instant());
  program(c, 0x2FE, {1, 2, 3, 4}, 0);
  CHECK_EQ(c.peek(0x2FE), 1);
  CHECK_EQ(c.peek(0x2FF), 2);
  CHECK_EQ(c.peek(0x200), 3);  // [DS] wraps to the start of the same page
  CHECK_EQ(c.peek(0x201), 4);
  CHECK_EQ(c.peek(0x300), 0xFF);
  Bytes big(300);
  for (size_t i = 0; i < big.size(); ++i) big[i] = static_cast<uint8_t>(i);
  program(c, 0x1000, big, 0);
  CHECK_EQ(c.peek(0x1000), 44);  // last 256 bytes of 300 [F-12]
  CHECK_EQ(c.peek(0x10FF), 43);
}

TEST(erase_sizes_and_timing) {
  Core c;
  for (uint32_t a = 0; a < 0x20000; a += 0x1000) c.poke(a, Bytes{0x00}.data(), 1);
  wren(c, 0);
  c.transfer(cat({0x20}, addr3(0x1234)), 0);  // 4 KB at 0x1000
  CHECK(c.busy());
  CHECK_EQ(c.next_event_s(), 0.05);
  CHECK_EQ(rdsr(c, 0.049) & 1, 1);
  CHECK_EQ(rdsr(c, 0.051) & 1, 0);
  CHECK_EQ(c.peek(0x1000), 0xFF);
  CHECK_EQ(c.peek(0x0000), 0x00);
  wren(c, 1);
  c.transfer(cat({0x52}, addr3(0x9000)), 1);  // 32 KB at 0x8000
  c.advance(1.2);
  CHECK_EQ(c.peek(0x8000), 0xFF);
  CHECK_EQ(c.peek(0xF000), 0xFF);
  CHECK_EQ(c.peek(0x10000), 0x00);
  wren(c, 2);
  c.transfer(cat({0xD8}, addr3(0x1FFFF)), 2);  // 64 KB at 0x10000
  c.advance(2.2);
  CHECK_EQ(c.peek(0x10000), 0xFF);
  CHECK_EQ(c.peek(0x1F000), 0xFF);
  CHECK_EQ(c.peek(0x0000), 0x00);
  wren(c, 3);
  c.transfer({0xC7}, 3);
  CHECK_EQ(c.next_event_s(), 3 + 153.0);
  c.advance(200);
  CHECK_EQ(c.peek(0x0000), 0xFF);
  CHECK_EQ(c.erases_done(), 4u);
}

TEST(block_protection_bp_tb) {
  Core c(instant());
  Events ev(c);
  wren(c, 0);
  c.transfer({0x01, 0x04}, 0);  // BP0 = 1, TB = 0: sector 511
  CHECK_EQ(rdsr(c, 0), 0x04);
  CHECK(c.sector_protected(511));
  CHECK(!c.sector_protected(510));
  wren(c, 0);
  c.transfer(cat(cat({0x12}, addr4(0x1FF0000)), Bytes{0x00}), 0);  // 4-byte PAGE PROGRAM
  CHECK_EQ(c.peek(0x1FF0000), 0xFF);
  CHECK_EQ(rdfsr(c, 0) & 0x12, 0x12);  // program + protection
  CHECK_EQ(rdsr(c, 0) & 0x02, 0x02);   // [DS] WEL stays set after a protection error
  CHECK_EQ(ev.count("protection_error"), 1);
  c.transfer({0x50}, 0);
  CHECK_EQ(rdfsr(c, 0), 0x80);
  wren(c, 0);
  c.transfer({0xC7}, 0);  // bulk erase with BP != 0 -> refused
  CHECK_EQ(rdfsr(c, 0) & 0x22, 0x22);
  c.transfer({0x50}, 0);
  wren(c, 0);
  c.transfer({0x01, 0x20 | 0x18}, 0);  // TB = 1, BP = 0110: sectors 0..31
  CHECK(c.sector_protected(31));
  CHECK(!c.sector_protected(32));
  CHECK(!c.sector_protected(511));
  wren(c, 0);
  c.transfer({0x01, 0x40 | 0x08}, 0);  // BP = 1010: all
  CHECK(c.sector_protected(256));
  CHECK(c.sector_protected(0));
}

TEST(srwd_and_wp_pin_block_status_write) {
  Core c(instant());
  Events ev(c);
  wren(c, 0);
  c.transfer({0x01, 0x80}, 0);  // SRWD = 1
  c.set_wp_n(false);
  wren(c, 0);
  c.transfer({0x01, 0x84}, 0);
  CHECK_EQ(rdsr(c, 0) & 0xFC, 0x80);
  CHECK_EQ(ev.count("status_write_protected"), 1);
  c.set_wp_n(true);
  wren(c, 0);
  c.transfer({0x01, 0x84}, 0);
  CHECK_EQ(rdsr(c, 0) & 0xFC, 0x84);
}

TEST(four_byte_mode_and_extended_address_register) {
  Core c(instant());
  c.poke(0x1000010, Bytes{0x5A}.data(), 1);
  CHECK_EQ(read(c, 0x000010, 1, 0)[0], 0xFF);  // EAR = 0: lower 128 Mb
  wren(c, 0);
  c.transfer({0xC5, 0x01}, 0);
  CHECK_EQ(c.ear(), 1);
  CHECK_EQ(read(c, 0x000010, 1, 0)[0], 0x5A);  // A24 from EAR
  c.transfer({0xB7}, 0);
  CHECK(c.four_byte());
  CHECK_EQ(rdfsr(c, 0) & 1, 1);
  Bytes r = c.transfer(cat(cat({0x03}, addr4(0x1000010)), zeros(1)), 0);
  CHECK_EQ(r[5], 0x5A);
  r = c.transfer(cat(cat({0x03}, addr4(0x0000010)), zeros(1)), 0);  // EAR ignored in 4-byte mode
  CHECK_EQ(r[5], 0xFF);
  c.transfer({0xE9}, 0);
  CHECK_EQ(rdfsr(c, 0) & 1, 0);
  // NVCR bit 0 = 0: 4-byte addressing after power-up; bit 1 = 0: upper segment [DS Table 8]
  wren(c, 0);
  c.transfer({0xB1, 0xFC, 0xFF}, 0);  // LSB first [F-8]
  CHECK_EQ(c.nvcr(), 0xFFFC);
  CHECK(!c.four_byte());
  c.power_on(1);
  CHECK(c.four_byte());
  CHECK_EQ(c.ear(), 1);
}

TEST(fast_read_dummy_cycles_and_wrap) {
  Core c(instant());
  for (uint32_t i = 0; i < 64; ++i) c.poke(i, Bytes{uint8_t(i)}.data(), 1);
  Bytes r = c.transfer(cat(cat({0x0B}, addr3(0x0E)), zeros(1 + 4)), 0);  // 8 dummy clocks
  CHECK_EQ(r[5], 0x0E);
  CHECK_EQ(r[6], 0x0F);
  CHECK_EQ(r[7], 0x10);
  // VCR: 4 dummy clocks are not a whole byte on one line -> use a bit-exact frame
  wren(c, 0);
  c.transfer({0x81, 0x40 | 0x08 | 0x00}, 0);  // dummy 4, XIP off, wrap 16 bytes
  CHECK_EQ(c.vcr(), 0x48);
  c.select(0);
  Bytes cmd = cat({0x0B}, addr3(0x0E));
  c.shift(cmd.data(), 32, 1, false, 0, 0);
  uint8_t d4[1] = {0};
  c.shift(d4, 4, 1, false, 0, 0);
  Bytes data(3 * 1);
  c.shift(data.data(), 24, 1, false, 0, 0);
  c.deselect(0);
  CHECK_EQ(data[0], 0x0E);
  CHECK_EQ(data[1], 0x0F);
  CHECK_EQ(data[2], 0x00);  // 16-byte wrap: 0x0F -> 0x00
}

TEST(quad_io_fast_read_and_lane_checks) {
  Core c(instant());
  Events ev(c);
  for (uint32_t i = 0; i < 16; ++i) c.poke(0x2000 + i, Bytes{uint8_t(0xC0 + i)}.data(), 1);
  // EBh in extended SPI: 1-4-4, 10 dummy clocks = 40 bits = 5 bytes on 4 lanes [DS Table 19]
  auto out = frame(c, {{{0xEB}, 1}, {cat(cat(addr3(0x2000), Bytes(5, 0xFF)), zeros(4)), 4}}, 0);
  CHECK_EQ(out[1][8], 0xC0);
  CHECK_EQ(out[1][11], 0xC3);
  CHECK_EQ(out[1][0], 0x00);  // address bits stay as the master wrote them (QS2)
  CHECK(!c.xip_active());     // XIP disabled in the VCR by default
  // 6Bh: 1-1-4, data on 4 lanes; sending the data on 1 lane is a width mismatch
  out = frame(c, {{cat(cat({0x6B}, addr3(0x2001)), zeros(1)), 1}, {zeros(2), 4}}, 0);
  CHECK_EQ(out[1][0], 0xC1);
  out = frame(c, {{cat(cat(cat({0x6B}, addr3(0x2001)), zeros(1)), zeros(2)), 1}}, 0);
  CHECK_EQ(ev.count("io_width_mismatch"), 1);
  CHECK_EQ(out[0][5], 0xFF);
  // 3Bh dual output, BBh dual I/O (8 dummy clocks = 2 bytes on 2 lanes)
  out = frame(c, {{cat(cat({0x3B}, addr3(0x2002)), zeros(1)), 1}, {zeros(1), 2}}, 0);
  CHECK_EQ(out[1][0], 0xC2);
  out = frame(c, {{{0xBB}, 1}, {cat(cat(addr3(0x2003), zeros(2)), zeros(1)), 2}}, 0);
  CHECK_EQ(out[1][5], 0xC3);
}

TEST(quad_protocol_35h_evcr_and_quad_program) {
  Core c(instant());
  Events ev(c);
  c.transfer({0x35}, 0);
  CHECK(c.protocol() == Protocol::Quad);
  CHECK_EQ(c.evcr() & 0x80, 0x00);
  // single-lane command in quad protocol: width mismatch, ignored
  c.transfer({0x06}, 0);
  CHECK_EQ(ev.count("io_width_mismatch"), 1);
  // 9Fh does not exist in quad protocol; AFh does
  frame(c, {{{0x9F, 0, 0}, 4}}, 0);
  CHECK(ev.last("command_ignored", "reason") == "not_in_protocol");
  auto out = frame(c, {{{0xAF, 0, 0, 0}, 4}}, 0);
  CHECK_EQ(out[0][1], 0x20);
  CHECK_EQ(out[0][2], 0xBA);
  frame(c, {{{0x06}, 4}}, 0);
  frame(c, {{cat(cat({0x32}, addr3(0x400)), Bytes{0xAB, 0xCD}), 4}}, 0);  // 4-4-4 program
  CHECK_EQ(c.peek(0x400), 0xAB);
  CHECK_EQ(c.peek(0x401), 0xCD);
  out = frame(c, {{cat(cat(cat({0x0B}, addr3(0x400)), zeros(5)), zeros(2)), 4}}, 0);  // 10 dummy
  CHECK_EQ(out[0][9], 0xAB);
  out = frame(c, {{{0x05, 0}, 4}}, 0);  // [F-6 note] status reads in quad protocol
  CHECK_EQ(out[0][1], 0x00);
  frame(c, {{{0xF5}, 4}}, 0);
  CHECK(c.protocol() == Protocol::Extended);
  // dual protocol through the EVCR (bit 6 = 0)
  wren(c, 0);
  c.transfer({0x61, 0xBF}, 0);  // bit 6 = 0: dual (bit 5 stays 1: no DTR)
  CHECK(c.protocol() == Protocol::Dual);
  out = frame(c, {{cat(cat(cat({0x0B}, addr3(0x400)), zeros(2)), zeros(1)), 2}}, 0);  // 8 dummy
  CHECK_EQ(out[0][6], 0xAB);
  c.power_on(1);  // volatile: back to the NVCR protocol
  CHECK(c.protocol() == Protocol::Extended);
}

TEST(extended_quad_program_1_4_4) {
  Core c(instant());
  wren(c, 0);
  frame(c, {{{0x38}, 1}, {cat(addr3(0x800), Bytes{0x01, 0x02, 0x03}), 4}}, 0);
  CHECK_EQ(c.peek(0x802), 0x03);
  wren(c, 0);
  frame(c, {{cat({0x32}, addr3(0x900)), 1}, {Bytes{0x55}, 4}}, 0);  // 1-1-4
  CHECK_EQ(c.peek(0x900), 0x55);
}

TEST(dtr_fast_read) {
  Core c(instant());
  c.poke(0x40, Bytes{0x9A, 0xBC}.data(), 2);
  // 0Dh: command SDR, address and data DTR; 6 dummy clocks = 12 bits on one lane
  c.select(0);
  Bytes cmd = {0x0D};
  c.shift(cmd.data(), 8, 1, false, 0, 0);
  Bytes a = addr3(0x40);
  c.shift(a.data(), 24, 1, true, 0, 0);
  Bytes dummy = {0, 0};
  c.shift(dummy.data(), 12, 1, true, 0, 0);
  Bytes data = zeros(2);
  c.shift(data.data(), 16, 1, true, 0, 0);
  c.deselect(0);
  CHECK_EQ(data[0], 0x9A);
  CHECK_EQ(data[1], 0xBC);
}

TEST(xip_mode_confirmation_bit) {
  Core c(instant());
  Events ev(c);
  c.poke(0x3000, Bytes{0x77, 0x88}.data(), 2);
  wren(c, 0);
  c.transfer({0x81, 0xF3}, 0);  // XIP enabled (bit 3 = 0), default dummy
  // EBh with DQ0 = 0 on the first dummy clock: stay in XIP
  auto out = frame(c, {{{0xEB}, 1}, {cat(cat(addr3(0x3000), Bytes{0x00, 0, 0, 0, 0}), zeros(1)), 4}}, 0);
  CHECK_EQ(out[1][8], 0x77);
  CHECK(c.xip_active());
  CHECK_EQ(ev.count("xip"), 1);
  // next S#-low period: no command, the address comes first
  // first dummy clock = high nibble of the first dummy byte; DQ0 = its bit 4
  out = frame(c, {{cat(cat(addr3(0x3001), Bytes{0x10, 0, 0, 0, 0}), zeros(1)), 4}}, 0);
  CHECK_EQ(out[0][8], 0x88);
  CHECK(!c.xip_active());  // confirmation bit 1: XIP left
  // NVCR XIP at power-on (bits 11:9 = 100: quad I/O)
  wren(c, 0);
  c.transfer({0xB1, 0xFF, 0xF9}, 0);
  c.power_on(1);
  CHECK(c.xip_active());
  CHECK_EQ(c.xip_command(), 0xEB);
}

TEST(suspend_resume_erase_with_reads_and_program) {
  Core c;
  for (uint32_t a = 0x10000; a < 0x20000; a += 0x100) c.poke(a, Bytes{0x00}.data(), 1);
  c.poke(0x30000, Bytes{0x42}.data(), 1);
  wren(c, 0);
  c.transfer(cat({0xD8}, addr3(0x10000)), 0);  // 0.15 s [DM]
  c.transfer({0x75}, 0.05);                    // suspend latency 30 us [DM]
  CHECK_EQ(rdfsr(c, 0.05001) & 0xC0, 0x00);    // still busy
  CHECK_EQ(rdfsr(c, 0.0501) & 0xC0, 0xC0);     // ready + erase suspended
  CHECK_EQ(rdsr(c, 0.0501) & 1, 0);
  CHECK_EQ(read(c, 0x30000, 1, 0.06)[0], 0x42);  // reads allowed during suspend
  program(c, 0x30001, {0x24}, 0.06);             // program during erase suspend
  c.advance(0.07);
  CHECK_EQ(c.peek(0x30001), 0x24);
  program(c, 0x10000, {0x00}, 0.07);  // inside the suspended sector: refused [F-18]
  CHECK_EQ(rdfsr(c, 0.07) & 0x12, 0x12);
  c.transfer({0x50}, 0.07);
  wren(c, 0.07);
  c.transfer(cat({0x20}, addr3(0x50000)), 0.07);  // no erase during suspend
  c.transfer({0x7A}, 0.08);                       // resume: 0.15 - 0.05003 s left
  CHECK(c.busy());
  CHECK_NEAR(c.next_event_s(), 0.08 + 0.15 - 0.05003, 1e-9);
  c.advance(0.1799);
  CHECK_EQ(c.peek(0x10000), 0x00);  // not yet
  c.advance(0.1801);
  CHECK_EQ(c.peek(0x10000), 0xFF);
  CHECK_EQ(c.peek(0x50000), 0xFF);
  CHECK_EQ(rdfsr(c, 0.3), 0x80);
}

TEST(software_reset_and_aborted_program) {
  Core c;
  Events ev(c);
  wren(c, 0);
  c.transfer({0x81, 0x13}, 0);
  c.transfer({0xB7}, 0);
  c.transfer({0x99}, 0);  // without 66h: ignored
  CHECK(ev.last("command_ignored", "reason") == "reset_not_enabled");
  CHECK(c.four_byte());
  wren(c, 0);
  c.transfer(cat(cat({0x02}, addr4(0x500)), Bytes{0x00}), 0);  // 4-byte mode is on
  CHECK(c.busy());
  c.transfer({0x66}, 1e-5);
  c.transfer({0x99}, 1e-5);
  CHECK_EQ(ev.count("operation_aborted"), 1);
  CHECK_EQ(c.peek(0x500), 0xFF);  // [F-11]
  CHECK(!c.four_byte());
  CHECK_EQ(c.vcr(), 0xFB);
  CHECK_EQ(rdsr(c, 2e-5), 0x00);
  // 66h followed by another command: the reset is no longer enabled
  c.transfer({0x66}, 1);
  c.transfer({0x05, 0}, 1);
  c.transfer({0x99}, 1);
  CHECK_EQ(ev.count("reset"), 1);
  // RESET# pin
  wren(c, 2);
  c.set_reset_n(false, 2);
  CHECK_EQ(rdsr(c, 2), 0xFF);  // nothing decoded while RESET# is low (MISO high)
  c.set_reset_n(true, 2.1);
  CHECK_EQ(rdsr(c, 2.1), 0x00);
}

TEST(deep_power_down) {
  Core c;
  Events ev(c);
  c.transfer({0xB9}, 0);
  CHECK(!c.deep_power_down());
  c.advance(4e-6);  // tDP 3 us [DM]
  CHECK(c.deep_power_down());
  Bytes id = c.transfer({0x9F, 0, 0}, 1e-3);
  CHECK_EQ(id[1], 0xFF);
  CHECK(ev.last("command_ignored", "reason") == "deep_power_down");
  c.transfer({0xAB}, 2e-3);
  CHECK(!c.deep_power_down());
  CHECK_EQ(c.transfer({0x9F, 0}, 2e-3 + 10e-6)[1], 0xFF);  // tRDP 30 us
  CHECK_EQ(c.transfer({0x9F, 0}, 2e-3 + 40e-6)[1], 0x20);
}

TEST(sfdp_header_and_basic_table) {
  Core c;
  Bytes r = c.transfer(cat(cat({0x5A}, addr3(0)), zeros(1 + 16)), 0);
  CHECK_EQ(r[5], 'S');
  CHECK_EQ(r[8], 'P');
  CHECK_EQ(r[10], 0x01);  // major revision
  CHECK_EQ(r[5 + 12], 0x30);  // parameter table pointer
  r = c.transfer(cat(cat({0x5A}, addr3(0x34)), zeros(1 + 4)), 0);  // DWORD 2: density
  CHECK_EQ(r[5], 0xFF);
  CHECK_EQ(r[8], 0x0F);
  CHECK_EQ(c.sfdp()[0x30 + 1], 0x20);  // 4 KB erase opcode
}

TEST(otp_program_read_and_lock) {
  Core c(instant());
  wren(c, 0);
  c.transfer(cat(cat({0x42}, addr3(0)), Bytes{0xDE, 0xAD}), 0);
  Bytes r = c.transfer(cat(cat({0x4B}, addr3(0)), zeros(1 + 2)), 0);
  CHECK_EQ(r[5], 0xDE);
  CHECK_EQ(r[6], 0xAD);
  wren(c, 0);
  c.transfer(cat(cat({0x42}, addr3(64)), Bytes{0xFE}), 0);  // control byte bit 0 = 0: lock
  wren(c, 0);
  c.transfer(cat(cat({0x42}, addr3(2)), Bytes{0x00}), 0);
  CHECK_EQ(c.otp()[2], 0xFF);
  CHECK_EQ(rdfsr(c, 0) & 0x12, 0x12);
}

TEST(volatile_and_nonvolatile_lock_bits) {
  Core c(instant());
  wren(c, 0);
  c.transfer(cat(cat({0xE5}, addr3(0x20000)), Bytes{0x01}), 0);  // sector 2 write lock
  CHECK_EQ(c.transfer(cat(cat({0xE8}, addr3(0x20000)), zeros(1)), 0)[4], 0x01);
  program(c, 0x20000, {0x00}, 0);
  CHECK_EQ(c.peek(0x20000), 0xFF);
  c.transfer({0x50}, 0);
  wren(c, 0);
  c.transfer(cat(cat({0xE5}, addr3(0x20000)), Bytes{0x03}), 0);  // lock down
  wren(c, 0);
  c.transfer(cat(cat({0xE5}, addr3(0x20000)), Bytes{0x00}), 0);
  CHECK_EQ(c.volatile_lock(2), 0x03);
  c.power_on(1);
  CHECK_EQ(c.volatile_lock(2), 0x00);
  wren(c, 1);
  c.transfer(cat({0xE3}, addr4(0x30000)), 1);
  CHECK(c.nv_locked(3));
  CHECK_EQ(c.transfer(cat(cat({0xE2}, addr4(0x30000)), zeros(1)), 1)[5], 0x00);
  c.power_on(2);
  CHECK(c.nv_locked(3));
  wren(c, 2);
  c.transfer({0xE4}, 2);
  CHECK(!c.nv_locked(3));
}

TEST(incomplete_and_unknown_commands) {
  Core c(instant());
  Events ev(c);
  wren(c, 0);
  c.select(0);
  Bytes p = cat(cat({0x02}, addr3(0x600)), Bytes{0x00});
  c.shift(p.data(), 36, 1, false, 0, 0);  // S# rises inside the first data byte
  c.deselect(0);
  CHECK_EQ(c.peek(0x600), 0xFF);
  CHECK_EQ(ev.count("incomplete_command"), 1);
  CHECK_EQ(rdsr(c, 0) & 2, 2);  // WEL unchanged
  c.transfer({0x77}, 0);
  CHECK_EQ(ev.count("unknown_command"), 1);
  c.transfer({0x2D, 0, 0}, 0);
  CHECK_EQ(ev.count("not_modeled"), 1);
}

TEST(clock_checks) {
  Core c(instant());
  Events ev(c);
  c.transfer(cat(cat({0x0B}, addr3(0)), zeros(2)), 0, 150e6);
  CHECK_EQ(ev.count("sclk_too_fast"), 1);
  wren(c, 0);
  c.transfer({0x81, 0x4B}, 0);  // 4 dummy clocks
  frame(c, {{{0xEB}, 1}, {cat(cat(addr3(0), zeros(2)), zeros(1)), 4}}, 0, 100e6);  // max 69 MHz
  CHECK_EQ(ev.count("dummy_cycles_too_few"), 2);  // also the 0Bh at 150 MHz above
  CHECK(ev.last("dummy_cycles_too_few", "max_mhz").substr(0, 2) == "69");
}

TEST(injected_failure_and_state_file) {
  Core c(instant());
  c.fail_next_operation();
  program(c, 0x700, {0x00}, 0);
  CHECK_EQ(c.peek(0x700), 0xFF);
  CHECK_EQ(rdfsr(c, 0) & 0x10, 0x10);
  CHECK_EQ(rdsr(c, 0) & 2, 0);
  program(c, 0x700, {0x3C}, 0);
  wren(c, 0);
  c.transfer({0x01, 0x20}, 0);
  wren(c, 0);
  c.transfer(cat({0xE3}, addr4(0x50000)), 0);
  const std::string path = "/tmp/mt25ql256_test_state.bin";
  c.save_state(path);
  Core d(instant());
  CHECK(d.load_state(path));
  CHECK_EQ(d.peek(0x700), 0x3C);
  CHECK_EQ(d.status() & 0xFC, 0x20);
  CHECK(d.nv_locked(5));
  std::remove(path.c_str());
  std::remove((path + ".nv").c_str());
  CHECK(!d.load_state("/tmp/does_not_exist_mt25ql256.bin"));
}

int main() { return mt::run_all(); }
