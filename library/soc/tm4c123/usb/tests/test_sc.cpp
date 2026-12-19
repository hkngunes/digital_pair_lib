// SystemC scenario: USB0 model with the CDC test firmware running in a CPU-like
// thread (8/16/32-bit TLM accesses, interrupt driven), enumerated by dt::usb::UsbHost.
#include <systemc>
#include <tlm>
#include <tlm_utils/simple_initiator_socket.h>

#include <cstdio>

#include "dt/common/bus.hpp"
#include "dt/soc/tm4c123/usb/usb_sc.hpp"
#include "dt/usb/usb_host.hpp"
#include "fw_usb_device.hpp"
#include "mini_test.hpp"

using namespace sc_core;
using namespace dt::soc::tm4c123::usb;

struct Cpu : sc_module {
  tlm_utils::simple_initiator_socket<Cpu> m{"m"};
  sc_in<bool> irq{"irq"};
  fw::UsbDevice* dev = nullptr;
  tlm::tlm_response_status last = tlm::TLM_OK_RESPONSE;
  SC_HAS_PROCESS(Cpu);
  explicit Cpu(sc_module_name n) : sc_module(n) { SC_THREAD(run); }
  uint32_t acc(bool wr, uint32_t off, unsigned len, uint32_t v) {
    tlm::tlm_generic_payload gp;
    uint8_t d[4] = {};
    dt::common::store_le(d, len, v);
    dt::common::make_access(gp, wr ? tlm::TLM_WRITE_COMMAND : tlm::TLM_READ_COMMAND, off, d, len);
    sc_time t(25, SC_NS);
    m->b_transport(gp, t);
    wait(t);
    last = gp.get_response_status();
    return wr ? 0 : static_cast<uint32_t>(dt::common::load_le(d, len));
  }
  void run() {
    dev->start();
    while (true) {
      if (!irq.read()) wait(irq.posedge_event());
      dev->isr();
    }
  }
};

struct Tester : sc_module {
  dt::usb::UsbHost* host = nullptr;
  Usb* usb = nullptr;
  fw::UsbDevice* dev = nullptr;
  sc_signal<bool>* clk_en = nullptr;
  sc_signal<double>* usbclk = nullptr;
  Cpu* cpu = nullptr;
  SC_HAS_PROCESS(Tester);
  explicit Tester(sc_module_name n) : sc_module(n) { SC_THREAD(run); }
  void run() {
    wait(host->enumerated_event());
    CHECK(host->enumerated());
    if (!host->enumerated()) { for (auto& l : host->host().log()) std::printf("    %s\n", l.c_str()); sc_stop(); return; }
    auto& h = host->host();
    CHECK(h.is_cdc());
    CHECK_STR(h.product(), "TM4C123 CDC test");
    CHECK(dev->configured());
    CHECK(h.cdc_set_line_coding(921600));
    CHECK(h.cdc_write("systemc ok"));
    CHECK_STR(h.cdc_read(64, 0.01), "SYSTEMC OK");
    wait(5, SC_MS);
    CHECK(usb->core().peek(FRAME, 2) > 0u);   // SOFs arrive every millisecond
    // Remote wake-up: host suspends; firmware drives resume; host answers with Resume.
    host->suspend_bus();
    wait(1, SC_MS);
    CHECK(usb->core().suspended());
    dev->remote_wakeup(true);
    wait(25, SC_MS);
    dev->remote_wakeup(false);
    CHECK(!usb->core().suspended());
    CHECK_EQ(dev->resumes, 1u);
    // USB PLL off: the device stops answering (and detaches).
    usbclk->write(0);
    wait(SC_ZERO_TIME); wait(SC_ZERO_TIME);
    CHECK(!usb->core().attached());
    usbclk->write(60e6);
    wait(SC_ZERO_TIME);
    // Clock gate: register access faults.
    *clk_en = false;
    wait(SC_ZERO_TIME);
    sc_spawn([this] { cpu->acc(false, POWER, 1, 0); });
    wait(1, SC_US);
    CHECK(cpu->last == tlm::TLM_GENERIC_ERROR_RESPONSE);
    sc_stop();
  }
};

int sc_main(int, char*[]) {
  Usb usb("usb0");
  dt::usb::UsbHost host("host");
  Cpu cpu("cpu");
  Tester tester("tester");
  sc_signal<bool> irq("irq"), attach("attach"), wake("wake"), clk_en("clk_en");
  sc_signal<double> usbclk("usbclk");
  clk_en.write(true);
  usbclk.write(60e6);
  cpu.m.bind(usb.bus);
  usb.irq(irq); cpu.irq(irq);
  usb.clk_en(clk_en); usb.usbclk_hz(usbclk);
  usb.attach(attach); host.attach(attach);
  usb.remote_wakeup(wake); host.remote_wakeup(wake);
  host.usb.bind(usb.usb);
  fw::Bus b{[&cpu](uint32_t o, unsigned n) { return cpu.acc(false, o, n, 0); },
            [&cpu](uint32_t o, unsigned n, uint32_t v) { cpu.acc(true, o, n, v); }};
  fw::UsbDevice dev(b, fw::UsbDevice::Kind::Cdc);
  cpu.dev = &dev;
  tester.host = &host; tester.usb = &usb; tester.dev = &dev; tester.clk_en = &clk_en; tester.usbclk = &usbclk;
  tester.cpu = &cpu;
  sc_start(sc_time(2, SC_SEC));
  return mt::run_all_already_run();
}
