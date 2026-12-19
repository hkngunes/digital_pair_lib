// Core-level USB tests (no SystemC): register behaviour, then a full enumeration of
// CDC-ACM and HID test firmware by the host stub over the transaction link.
#include <algorithm>

#include "dt/soc/tm4c123/usb/usb_core.hpp"
#include "dt/usb/usb_host_stub.hpp"
#include "fw_usb_device.hpp"
#include "mini_test.hpp"

using namespace dt::soc::tm4c123::usb;
using dt::usb::BusEvent;
using dt::usb::Handshake;
using dt::usb::Pid;
using dt::usb::UsbTxn;

namespace {

struct CoreLink : dt::usb::HostLink {
  Core& dev;
  fw::UsbDevice* fw = nullptr;
  Ps now = 0;
  uint16_t frame = 0;
  double next_sof = 1e-3;
  bool sof = false;
  explicit CoreLink(Core& d) : dev(d) {}
  void run_fw() { for (int g = 0; g < 100 && fw && dev.irq_level(); ++g) fw->isr(); }
  void advance(double s) {
    const double end = now * 1e-12 + s;
    while (sof && next_sof <= end) {
      now = Ps(next_sof * 1e12);
      dev.bus_event(BusEvent::Sof, frame++, now);
      run_fw();
      next_sof += 1e-3;
    }
    now = Ps(end * 1e12);
    run_fw();
  }
  void transact(UsbTxn& t) override { dev.transaction(t, now); advance(t.bus_time_s()); }
  void bus_event(BusEvent e, uint16_t f) override { dev.bus_event(e, f, now); run_fw(); }
  void wait_s(double s) override { advance(s); }
  bool device_attached() override { return dev.attached(); }
};

uint32_t R(Core& c, uint32_t off, unsigned len = 1) { return c.read(off, len, 0); }
void W(Core& c, uint32_t off, uint32_t v, unsigned len = 1) { c.write(off, len, v, 0); }

void connect(Core& c) {
  W(c, GPCS, GPCS_DEVMODOTG | GPCS_DEVMOD);
  W(c, POWER, R(c, POWER) & ~POWER_PWRDNPHY);
  W(c, POWER, R(c, POWER) | POWER_SOFTCONN);
}

}  // namespace

TEST(reset_values_and_map) {
  Core c;
  CHECK_EQ(c.peek(TXIE, 2), 0xFFFFu);
  CHECK_EQ(c.peek(RXIE, 2), 0xFFFEu);
  CHECK_EQ(c.peek(IE, 1), 0x06u);
  CHECK_EQ(c.peek(POWER, 1), 0x20u);
  CHECK_EQ(c.peek(DEVCTL, 1), 0x99u);   // device, VBUS valid, session
  CHECK_EQ(c.peek(PP, 4), RESET_PP);
  CHECK(c.has_register(EP_BASE + 7 * EP_STRIDE + EP_RXINTERVAL));
  CHECK(!c.has_register(0x10));
  CHECK(!c.has_register(0x200));        // integrated DMA registers do not exist on TM4C123
  CHECK(!c.attached());
}

TEST(soft_connect_and_attach) {
  Core c;
  int changes = 0;
  c.on_attach = [&](bool) { ++changes; };
  W(c, POWER, POWER_SOFTCONN | POWER_PWRDNPHY);
  CHECK(!c.attached());                 // PHY powered down
  connect(c);
  CHECK(c.attached());
  c.set_vbus(false, 0);
  CHECK(!c.attached());
  CHECK_EQ(c.peek(DEVCTL, 1), 0x80u);
  c.set_vbus(true, 0);
  c.set_clock_ok(false, 0);
  CHECK(!c.attached());
  c.set_clock_ok(true, 0);
  CHECK(c.attached());
  CHECK_EQ(changes, 5);
}

TEST(interrupt_status_read_to_clear) {
  Core c;
  connect(c);
  W(c, IE, IS_RESET | IS_SOF);
  c.bus_event(BusEvent::ResetStart, 0, 0);
  CHECK(R(c, POWER) & POWER_RESET);
  c.bus_event(BusEvent::ResetEnd, 0, 0);
  c.bus_event(BusEvent::Sof, 0x123, 0);
  CHECK(c.irq_level());
  CHECK_EQ(c.peek(IS, 1), uint32_t(IS_RESET | IS_SOF));
  CHECK_EQ(R(c, IS), uint32_t(IS_RESET | IS_SOF));
  CHECK_EQ(R(c, IS), 0u);
  CHECK(!c.irq_level());
  CHECK_EQ(R(c, FRAME, 2), 0x123u);
}

TEST(ep0_setup_in_out_and_stall) {
  Core c;
  connect(c);
  UsbTxn s; s.pid = Pid::Setup; s.data = {0x80, 6, 0, 1, 0, 0, 18, 0};
  c.transaction(s, 0);
  CHECK(s.result == Handshake::Ack);
  CHECK(c.irq_level());
  CHECK_EQ(R(c, TXIS, 2), 1u);
  CHECK_EQ(R(c, CSRL0) & CSRL0_RXRDY, uint32_t(CSRL0_RXRDY));
  CHECK_EQ(R(c, COUNT0), 8u);
  CHECK_EQ(R(c, FIFO0, 4), 0x01000680u);   // 32-bit FIFO read pops 4 bytes
  CHECK_EQ(R(c, FIFO0, 4), 0x00120000u);
  W(c, CSRL0, CSRL0_RXRDYC);
  UsbTxn in; in.pid = Pid::In;
  c.transaction(in, 0);
  CHECK(in.result == Handshake::Nak);       // no TXRDY yet
  for (int i = 0; i < 18; ++i) W(c, FIFO0, i);
  W(c, CSRL0, CSRL0_TXRDY | CSRL0_DATAEND);
  c.transaction(in, 0);
  CHECK(in.result == Handshake::Ack);
  CHECK_EQ(in.data.size(), size_t(18));
  CHECK(in.data1);                          // first data packet is DATA1
  CHECK(R(c, CSRL0) & CSRL0_DATAEND);       // until the status stage [B-3]
  UsbTxn st; st.pid = Pid::Out; st.data1 = true;
  c.transaction(st, 0);
  CHECK(st.result == Handshake::Ack);
  CHECK_EQ(R(c, CSRL0), 0u);
  // Unsupported request: firmware stalls, host sees STALL once, STALLED set.
  c.transaction(s, 0);
  R(c, FIFO0, 4); R(c, FIFO0, 4);
  W(c, CSRL0, R(c, CSRL0) | CSRL0_STALL | CSRL0_RXRDYC);
  c.transaction(in, 0);
  CHECK(in.result == Handshake::Stall);
  CHECK_EQ(R(c, CSRL0) & (CSRL0_STALLED | CSRL0_STALL), uint32_t(CSRL0_STALLED));
  W(c, CSRL0, R(c, CSRL0) & ~CSRL0_STALLED);
  CHECK_EQ(R(c, CSRL0), 0u);
}

TEST(setup_while_busy_sets_setend) {
  Core c;
  connect(c);
  UsbTxn s; s.pid = Pid::Setup; s.data = {0x80, 6, 0, 1, 0, 0, 64, 0};
  c.transaction(s, 0);
  c.transaction(s, 0);
  CHECK(R(c, CSRL0) & CSRL0_SETEND);
  W(c, CSRL0, CSRL0_SETENDC);
  CHECK(!(R(c, CSRL0) & CSRL0_SETEND));
}

TEST(bulk_endpoints_toggle_dpb_stall) {
  Core c;
  connect(c);
  W(c, EPIDX, 1); W(c, TXFIFOSZ, FIFOSZ_DPB | 3); W(c, RXFIFOSZ, 3);
  W(c, EP_BASE + 0x10 + EP_TXMAXP, 64, 2); W(c, EP_BASE + 0x10 + EP_RXMAXP, 64, 2);
  // IN: double buffered -> TXRDY clears right after the first commit.
  for (int i = 0; i < 64; ++i) W(c, FIFO0 + 4, 'A');
  W(c, EP_BASE + 0x10 + EP_TXCSRL, TXCSRL_TXRDY);
  CHECK_EQ(R(c, EP_BASE + 0x10 + EP_TXCSRL) & (TXCSRL_TXRDY | TXCSRL_FIFONE), uint32_t(TXCSRL_FIFONE));
  W(c, FIFO0 + 4, 'B', 1);
  W(c, EP_BASE + 0x10 + EP_TXCSRL, TXCSRL_TXRDY);
  CHECK(R(c, EP_BASE + 0x10 + EP_TXCSRL) & TXCSRL_TXRDY);  // both buffers full
  UsbTxn in; in.pid = Pid::In; in.ep = 1;
  c.transaction(in, 0);
  CHECK(in.result == Handshake::Ack && in.data.size() == 64 && !in.data1);
  c.transaction(in, 0);
  CHECK(in.result == Handshake::Ack && in.data.size() == 1 && in.data1);
  c.transaction(in, 0);
  CHECK(in.result == Handshake::Nak);
  W(c, EP_BASE + 0x10 + EP_TXCSRL, TXCSRL_CLRDT);
  // OUT: single buffered; second packet NAKed until RXRDY cleared; duplicate dropped.
  UsbTxn o; o.pid = Pid::Out; o.ep = 1; o.data1 = false; o.data = {1, 2, 3};
  c.transaction(o, 0);
  CHECK(o.result == Handshake::Ack);
  CHECK_EQ(R(c, EP_BASE + 0x10 + EP_RXCOUNT, 2), 3u);
  CHECK_EQ(R(c, EP_BASE + 0x10 + EP_RXCSRL) & (RXCSRL_RXRDY | RXCSRL_FULL), uint32_t(RXCSRL_RXRDY | RXCSRL_FULL));
  UsbTxn o2 = o; o2.data1 = true; o2.data = {4};
  c.transaction(o2, 0);
  CHECK(o2.result == Handshake::Nak);
  CHECK_EQ(R(c, FIFO0 + 4, 2), 0x0201u);
  W(c, EP_BASE + 0x10 + EP_RXCSRL, R(c, EP_BASE + 0x10 + EP_RXCSRL) & ~RXCSRL_RXRDY);
  CHECK_EQ(R(c, EP_BASE + 0x10 + EP_RXCSRL), 0u);
  c.transaction(o, 0);                       // DATA0 again = repeated packet
  CHECK(o.result == Handshake::Ack);
  CHECK_EQ(c.out_packets_queued(1), 0u);
  c.transaction(o2, 0);
  CHECK(o2.result == Handshake::Ack);
  CHECK_EQ(c.out_packets_queued(1), 1u);
  // STALL on IN endpoint 1.
  W(c, EP_BASE + 0x10 + EP_TXCSRL, TXCSRL_STALL);
  c.transaction(in, 0);
  CHECK(in.result == Handshake::Stall);
  CHECK(R(c, EP_BASE + 0x10 + EP_TXCSRL) & TXCSRL_STALLED);
  W(c, EP_BASE + 0x10 + EP_TXCSRL, R(c, EP_BASE + 0x10 + EP_TXCSRL) & ~(TXCSRL_STALL | TXCSRL_STALLED));
  CHECK_EQ(R(c, EP_BASE + 0x10 + EP_TXCSRL), 0u);
}

TEST(address_filter_and_reset_clears_address) {
  Core c;
  connect(c);
  W(c, FADDR, 9);
  UsbTxn in; in.pid = Pid::In; in.addr = 3;
  c.transaction(in, 0);
  CHECK(in.result == Handshake::Timeout);
  c.bus_event(BusEvent::ResetStart, 0, 0);
  CHECK_EQ(c.address(), 0u);
  c.bus_event(BusEvent::ResetEnd, 0, 0);
}

TEST(enumerate_cdc_and_echo) {
  Core c;
  CoreLink link(c);
  fw::Bus b{[&](uint32_t o, unsigned n) { return c.read(o, n, link.now); },
            [&](uint32_t o, unsigned n, uint32_t v) { c.write(o, n, v, link.now); }};
  fw::UsbDevice dev(b, fw::UsbDevice::Kind::Cdc);
  link.fw = &dev;
  link.sof = true;
  dev.start();
  dt::usb::HostStub host(link);
  CHECK(host.wait_attach(0.1));
  const bool ok = host.enumerate();
  CHECK(ok);
  if (!ok) { for (auto& l : host.log()) std::printf("    %s\n", l.c_str()); return; }
  CHECK_EQ(host.address(), 7u);
  CHECK_EQ(c.address(), 7u);
  CHECK(dev.configured());
  CHECK(host.is_cdc());
  CHECK(!host.is_hid());
  CHECK_EQ(host.vid(), 0x1234u);
  CHECK_STR(host.product(), "TM4C123 CDC test");
  CHECK_STR(host.manufacturer(), "Dijital Ikiz");
  CHECK(host.cdc_set_line_coding(115200));
  CHECK_EQ(dev.line_coding[0] | dev.line_coding[1] << 8 | dev.line_coding[2] << 16, 115200);
  const auto lc = host.cdc_get_line_coding();
  CHECK_EQ(lc.size(), size_t(7));
  CHECK(host.cdc_set_control_line_state(true, true));
  CHECK_EQ(dev.control_lines, 3u);
  const auto note = host.cdc_notification(0.01);
  CHECK_EQ(note.size(), size_t(10));
  CHECK(host.cdc_write("hello usb"));
  CHECK_STR(host.cdc_read(64, 0.05), "HELLO USB");
  std::string big(150, 'x');
  CHECK(host.cdc_write(big));                // 3 packets: 64 + 64 + 22
  std::string back;
  for (int i = 0; i < 5 && back.size() < 150; ++i) back += host.cdc_read(200, 0.05);
  CHECK_EQ(back.size(), size_t(150));
  CHECK_EQ(back[149], 'X');
  // Unsupported request -> STALL seen by the host, firmware recovers.
  dt::usb::SetupPacket bad; bad.bmRequestType = 0xC0; bad.bRequest = 0x55; bad.wLength = 4;
  CHECK(host.control(bad).status == Handshake::Stall);
  CHECK_EQ(dev.stalls_sent, 1u);
  CHECK(host.cdc_set_control_line_state(false, false));
  CHECK(dev.resets >= 2u);
  // Suspend / resume and remote wake-up.
  bool wake = false;
  c.on_remote_wakeup = [&](bool on) { wake |= on; };
  host.suspend();
  CHECK(c.suspended());
  CHECK_EQ(dev.suspends, 1u);
  dev.remote_wakeup(true);
  CHECK(wake);
  dev.remote_wakeup(false);
  host.resume();
  CHECK(!c.suspended());
  CHECK_EQ(dev.resumes, 1u);
}

TEST(enumerate_hid) {
  Core c;
  CoreLink link(c);
  fw::Bus b{[&](uint32_t o, unsigned n) { return c.read(o, n, link.now); },
            [&](uint32_t o, unsigned n, uint32_t v) { c.write(o, n, v, link.now); }};
  fw::UsbDevice dev(b, fw::UsbDevice::Kind::Hid);
  link.fw = &dev;
  dev.start();
  dt::usb::HostStub host(link);
  CHECK(host.wait_attach(0.1));
  CHECK(host.enumerate());
  CHECK(host.is_hid());
  CHECK_EQ(host.pid(), 0x5602u);
  const auto rd = host.hid_report_descriptor();
  CHECK_EQ(rd.size(), size_t(45));
  CHECK_EQ(rd[0], 0x05);
  const auto rep = host.hid_read_report(0.01);
  CHECK_EQ(rep.size(), size_t(8));
  CHECK_EQ(rep[2], 0x04);
  CHECK(dev.hid_sent);
  Handshake h = Handshake::Ack;
  const auto none = host.in_transfer(0x81, 8, 8, 0.002, &h);
  CHECK(none.empty() && h == Handshake::Nak);
}

int main() { return mt::run_all(); }
