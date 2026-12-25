// SPDX-License-Identifier: Apache-2.0
// I2C core tests (plain C++, no SystemC). A fake bus answers the master's phases.
#include <functional>
#include <vector>

#include "dt/soc/tm4c123/i2c/i2c_core.hpp"
#include "mini_test.hpp"

using namespace dt::soc::tm4c123::i2c;

namespace {
struct Rig {
  Core c;
  Ps now = 0;
  std::vector<BusOp> seen;
  std::vector<std::string> events;
  std::function<BusResult(const BusOp&)> slave = [](const BusOp& op) {
    BusResult r;
    r.ack = op.kind == OpKind::Start ? op.addr == 0x50 : true;
    r.data = 0x5A;
    return r;
  };
  Rig() : c(Config{1}) {
    c.publisher().set_local_sink([this](const dt::obs::Event& e) { events.push_back(e.type); });
    dt::obs::Hub::instance().set_level(c.publisher().source(), dt::obs::Level::Trace);
  }
  bool saw(const std::string& t) const {
    for (auto& e : events) if (e == t) return true;
    return false;
  }
  void run() {  // what the SystemC wrapper's master thread does
    while (auto op = c.master_next_op()) {
      now += op->duration;
      seen.push_back(*op);
      c.master_op_done(slave(*op), now);
    }
  }
  void cmd(uint32_t v) { c.write(I2CMCS, v, now); run(); }
  uint32_t mcs() { return c.read(I2CMCS, now); }
};
}  // namespace

TEST(reset_values) {
  Rig r;
  CHECK_EQ(r.c.peek(I2CMCS), MCS_IDLE);
  CHECK_EQ(r.c.peek(I2CMTPR), 0x1u);
  CHECK_EQ(r.c.peek(I2CMBMON), 0x3u);
  CHECK_EQ(r.c.peek(I2CPP), 0x1u);
  CHECK_EQ(r.c.peek(I2CSCSR), 0u);
  CHECK(r.c.has_register(I2CMCR2));
  CHECK(!r.c.has_register(0x028));
  CHECK(r.c.has_register(I2CSACKCTL));
  CHECK(!r.c.has_register(0x824));
}

TEST(scl_from_tpr) {
  Rig r;
  r.c.write(I2CMTPR, 7, 0);                 // TivaWare 100 kHz at 16 MHz
  CHECK_NEAR(r.c.scl_hz(), 100e3, 1e-6);
  r.c.write(I2CMTPR, 1, 0);
  CHECK_NEAR(r.c.scl_hz(), 400e3, 1e-6);
  r.c.set_sysclk_hz(80e6, 0);
  r.c.write(I2CMTPR, 39, 0);                // 80 MHz / (2 * 40 * 10) = 100 kHz
  CHECK_NEAR(r.c.scl_hz(), 100e3, 1e-6);
  r.c.write(I2CMTPR, 3, 0);                 // 1 MHz fast-plus
  CHECK_NEAR(r.c.scl_hz(), 1e6, 1e-6);
  CHECK_NEAR(r.c.scl_hz(true), 80e6 / (2.0 * 4 * 3), 1e-3);
}

TEST(disabled_master_ignores_commands) {
  Rig r;
  r.c.write(I2CMSA, 0x50 << 1, 0);
  r.cmd(0x7);
  CHECK(r.seen.empty());
  CHECK(r.saw("master_disabled"));
}

TEST(single_send_ok) {
  Rig r;
  r.c.write(I2CMCR, MCR_MFE, 0);
  r.c.write(I2CMTPR, 7, 0);
  r.c.write(I2CMSA, 0x50 << 1, 0);
  r.c.write(I2CMDR, 0xA1, 0);
  r.c.write(I2CMIMR, MINT_IM, 0);
  r.c.write(I2CMCS, 0x7, 0);
  CHECK_EQ(r.mcs() & (MCS_BUSY | MCS_BUSBSY), MCS_BUSY | MCS_BUSBSY);
  r.run();
  CHECK_EQ(r.seen.size(), 3u);
  CHECK(r.seen[0].kind == OpKind::Start && !r.seen[0].read && r.seen[0].addr == 0x50);
  CHECK(r.seen[1].kind == OpKind::Write && r.seen[1].data == 0xA1);
  CHECK(r.seen[2].kind == OpKind::Stop);
  CHECK_EQ(r.now, to_ps(9.5e-5 + 9e-5 + 1e-5));  // 100 kHz: 9.5 + 9 + 1 clocks
  CHECK_EQ(r.mcs(), MCS_IDLE);
  CHECK(r.c.irq_level());
  CHECK_EQ(r.c.peek(I2CMMIS), MINT_IM);
  r.c.write(I2CMICR, MINT_IM, 0);
  CHECK(!r.c.irq_level());
}

TEST(address_nack_with_stop) {
  Rig r;
  r.c.write(I2CMCR, MCR_MFE, 0);
  r.c.write(I2CMSA, 0x33 << 1, 0);
  r.cmd(0x7);
  CHECK_EQ(r.seen.size(), 2u);                // Start, (data skipped), Stop
  CHECK(r.seen[1].kind == OpKind::Stop);
  CHECK_EQ(r.mcs(), MCS_ERROR | MCS_ADRACK | MCS_DATACK | MCS_IDLE);   // 0x2E on the board [I-13]
}

TEST(burst_send_error_then_stop) {
  Rig r;
  r.c.write(I2CMCR, MCR_MFE, 0);
  r.c.write(I2CMSA, 0x50 << 1, 0);
  r.slave = [](const BusOp& op) { BusResult x; x.ack = op.kind == OpKind::Start || op.data != 0xEE; return x; };
  r.c.write(I2CMDR, 0x01, 0);
  r.cmd(0x3);                                  // BURST_SEND_START
  CHECK_EQ(r.mcs(), MCS_BUSBSY);               // holding the bus, not idle
  CHECK_EQ(r.c.peek(I2CMBMON) & MBMON_SCL, 0u);
  r.c.write(I2CMDR, 0xEE, 0);
  r.cmd(0x1);                                  // BURST_SEND_CONT -> data NACK
  CHECK_EQ(r.mcs() & (MCS_ERROR | MCS_DATACK), MCS_ERROR | MCS_DATACK);
  r.cmd(0x1);                                  // ignored after an error
  CHECK(r.saw("ignored_command"));
  r.cmd(0x4);                                  // BURST_SEND_ERROR_STOP
  CHECK_EQ(r.mcs(), MCS_IDLE);
  CHECK(r.seen.back().kind == OpKind::Stop);
}

TEST(burst_receive_with_ack_and_repeated_start) {
  Rig r;
  r.c.write(I2CMCR, MCR_MFE, 0);
  r.c.write(I2CMSA, 0x50 << 1, 0);
  r.c.write(I2CMDR, 0x10, 0);
  r.cmd(0x3);                                  // write register pointer, hold the bus
  r.c.write(I2CMSA, (0x50 << 1) | MSA_RS, 0);
  r.cmd(0xB);                                  // repeated START, read with ACK
  CHECK(r.seen[2].kind == OpKind::Start && r.seen[2].repeated && r.seen[2].read);
  CHECK(r.seen[3].kind == OpKind::Read && r.seen[3].ack);
  CHECK_EQ(r.c.peek(I2CMDR), 0x5Au);
  r.cmd(0x9);                                  // RECEIVE_CONT: read with ACK
  CHECK(r.seen.back().kind == OpKind::Read && r.seen.back().ack);
  r.cmd(0x5);                                  // RECEIVE_FINISH: NACK + STOP
  CHECK(r.seen[r.seen.size() - 2].kind == OpKind::Read && !r.seen[r.seen.size() - 2].ack);
  CHECK(r.seen.back().kind == OpKind::Stop);
  CHECK_EQ(r.mcs(), MCS_IDLE);
}

TEST(arbitration_lost_and_bus_busy) {
  Rig r;
  r.c.write(I2CMCR, MCR_MFE, 0);
  r.c.set_bus_busy(true, 0);
  CHECK_EQ(r.mcs(), MCS_IDLE | MCS_BUSBSY);
  r.c.write(I2CMSA, 0x50 << 1, 0);
  r.slave = [](const BusOp&) { BusResult x; x.arb_lost = true; return x; };
  r.cmd(0x7);
  CHECK_EQ(r.seen.size(), 1u);
  CHECK_EQ(r.mcs(), MCS_ARBLST | MCS_ERROR | MCS_IDLE | MCS_BUSBSY);
}

TEST(clock_timeout) {
  Rig r;
  r.c.write(I2CMCR, MCR_MFE, 0);
  r.c.write(I2CMTPR, 7, 0);
  r.c.write(I2CMCLKOCNT, 2, 0);
  CHECK_NEAR(r.c.clock_timeout_s(), 32 / 100e3, 1e-12);  // [I-6]
  r.c.write(I2CMSA, 0x50 << 1, 0);
  r.c.write(I2CMIMR, MINT_CLK, 0);
  r.slave = [](const BusOp& op) { BusResult x; x.ack = true; x.timed_out = op.kind == OpKind::Write; return x; };
  r.cmd(0x7);
  CHECK_EQ(r.mcs() & (MCS_CLKTO | MCS_ERROR | MCS_IDLE), MCS_CLKTO | MCS_ERROR | MCS_IDLE);
  CHECK_EQ(r.c.peek(I2CMRIS), MINT_IM | MINT_CLK);
  CHECK(r.c.irq_level());
}

TEST(high_speed_master_code) {
  Rig r;
  r.c.write(I2CMCR, MCR_MFE, 0);
  r.c.write(I2CMSA, 0x08, 0);                   // master code 0000 1000 -> address field 0x04
  r.cmd(0x13);                                   // HS needs I2CPC.HS and MTPR.HS
  CHECK(r.saw("unsupported_feature"));
  CHECK(r.seen.empty());
  r.c.write(I2CPC, PC_HS, 0);
  r.c.write(I2CMTPR, MTPR_HS | 1, 0);
  r.slave = [](const BusOp& op) { BusResult x; x.ack = op.kind != OpKind::Start || op.addr == 0x50; return x; };
  r.cmd(0x13);
  CHECK_EQ(r.mcs() & MCS_ERROR, 0u);             // NACK of the master code is normal
  CHECK(r.c.high_speed_active());
  r.c.write(I2CMSA, 0x50 << 1, 0);
  r.cmd(0x7);
  CHECK(r.seen[1].repeated && r.seen[1].high_speed);
  CHECK_NEAR(r.seen[1].scl_hz, 16e6 / (2.0 * 2 * 3), 1e-3);  // 1.33 MHz Hs clock at 16 MHz
  CHECK(!r.c.high_speed_active());
}

TEST(pins_not_routed_gives_nack) {
  Rig r;
  r.c.write(I2CMCR, MCR_MFE, 0);
  r.c.set_pins_ok(false);
  r.c.write(I2CMSA, 0x50 << 1, 0);
  r.cmd(0x7);
  CHECK(r.saw("pins_not_routed"));
  CHECK_EQ(r.mcs() & MCS_ADRACK, MCS_ADRACK);
}

TEST(slave_receive_flow) {
  Rig r;
  r.c.write(I2CMCR, MCR_SFE, 0);
  r.c.write(I2CSOAR, 0x3C, 0);
  CHECK(!r.c.slave_start(0x3C, false, 0));      // DA still 0
  r.c.write(I2CSCSR, SCSR_DA, 0);
  r.c.write(I2CSIMR, SINT_DATA | SINT_START | SINT_STOP, 0);
  CHECK(!r.c.slave_start(0x3D, false, 0));
  CHECK(r.c.slave_start(0x3C, false, 0));
  CHECK_EQ(r.c.peek(I2CSRIS), SINT_START);
  r.c.slave_write_byte(0x11, 0);
  CHECK_EQ(r.c.peek(I2CSCSR), SCSR_RREQ | SCSR_FBR);
  CHECK(r.c.slave_rx_pending());
  CHECK_EQ(r.c.read(I2CSDR, 0), 0x11u);
  CHECK(!r.c.slave_rx_pending());
  CHECK(r.c.slave_rx_ack());
  r.c.slave_write_byte(0x22, 0);
  CHECK_EQ(r.c.peek(I2CSCSR), SCSR_RREQ);       // FBR only for the first byte
  r.c.write(I2CSACKCTL, SACK_OEN | SACK_OVAL, 0);
  (void)r.c.read(I2CSDR, 0);
  CHECK(!r.c.slave_rx_ack());                   // ACK override -> NACK [I-8]
  r.c.slave_stop(0);
  CHECK_EQ(r.c.peek(I2CSRIS), SINT_START | SINT_DATA | SINT_STOP);
  CHECK(r.c.irq_level());
  r.c.write(I2CSICR, SINT_START | SINT_DATA | SINT_STOP, 0);
  CHECK(!r.c.irq_level());
}

TEST(slave_transmit_flow_and_oar2) {
  Rig r;
  r.c.write(I2CMCR, MCR_SFE, 0);
  r.c.write(I2CSOAR, 0x3C, 0);
  r.c.write(I2CSOAR2, SOAR2_EN | 0x2A, 0);
  r.c.write(I2CSCSR, SCSR_DA, 0);
  CHECK(r.c.slave_start(0x2A, true, 0));
  CHECK_EQ(r.c.peek(I2CSCSR), SCSR_TREQ | SCSR_OAR2SEL);
  r.c.write(I2CSDR, 0x77, 0);
  CHECK(!r.c.slave_tx_pending());
  CHECK_EQ(r.c.slave_tx_byte(), 0x77u);
  r.c.slave_master_ack(true, 0);                // master wants more
  CHECK(r.c.slave_tx_pending());
  r.c.write(I2CSDR, 0x78, 0);
  r.c.slave_master_ack(false, 0);               // last byte
  CHECK(!r.c.slave_tx_pending());
  r.c.slave_stop(0);
  CHECK(!r.c.slave_addressed());
}

TEST(slave_disable_releases_stretch) {
  Rig r;
  int svc = 0;
  r.c.on_slave_service = [&] { ++svc; };
  r.c.write(I2CMCR, MCR_SFE, 0);
  r.c.write(I2CSOAR, 0x3C, 0);
  r.c.write(I2CSCSR, SCSR_DA, 0);
  CHECK(r.c.slave_start(0x3C, true, 0));
  r.c.write(I2CSCSR, 0, 0);
  CHECK(!r.c.slave_tx_pending());
  CHECK(svc > 0);
  CHECK(r.saw("slave_abort"));
}

int main() { return mt::run_all(); }
