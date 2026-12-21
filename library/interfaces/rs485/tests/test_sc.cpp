// RS-485 transceiver SystemC scenarios. Nodes are serial endpoints (the library's virtual COM
// port at frame or signal level) behind LTC2855, ADM2682E and ADM2491E transceivers:
//   A  half duplex, three parts on one line: request, reply, own echo
//   B  DE released before the last character ended (classic firmware bug)
//   C  two drivers at once: collision
//   D  LTC2855 woken from shutdown together with the first start bit: first byte lost
//   E  ADM2491E without bus-side supply (VDD2)
//   F  full duplex (Y/Z and A/B on separate pairs): no echo, no collision
//   G  signal level through the line net, DE from a GPIO-like pin
//   H  idle terminated line without bias: ADM2491E indeterminate, bias fixes it
//   I  more than two terminations on one line (LTC2855 TE pins)
#include <systemc>

#include <string>
#include <vector>

#include "dt/common/net.hpp"
#include "dt/interfaces/rs485/rs485_sc.hpp"
#include "dt/serial/serial_endpoint.hpp"
#include "mini_test.hpp"

using namespace sc_core;
namespace r = dt::interfaces::rs485;
using dt::common::Drive;
using dt::common::Net;
using dt::serial::SerialEndpoint;

namespace {
struct Ev { std::string src, type; std::map<std::string, std::string> data; };
std::vector<Ev> g_ev;
int count(const std::string& src, const std::string& type) {
  int n = 0;
  for (auto& e : g_ev) n += e.src == src && e.type == type;
  return n;
}
const Ev* last(const std::string& src, const std::string& type) {
  for (auto it = g_ev.rbegin(); it != g_ev.rend(); ++it)
    if (it->src == src && it->type == type) return &*it;
  return nullptr;
}
r::Params part(r::Part p, bool de = false, bool re_n = false) {
  r::Params x;
  x.core.part = p;
  x.core.de = de;
  x.core.re_n = re_n;
  return x;
}
dt::serial::EndpointParams ep() {
  dt::serial::EndpointParams e;
  e.baud = 115200;
  e.log_bytes = false;
  return e;
}
constexpr double kChar_s = 10.0 / 115200;   // 8N1 character

// A GPIO pad stand-in: one driver on a net.
struct Pin : sc_module {
  dt::common::NetPort out{"out"};
  int id = -1;
  bool level = false;
  explicit Pin(sc_module_name n, bool l) : sc_module(n), level(l) {}
  void start_of_simulation() override { id = out->register_driver(name()); out->drive(id, level ? Drive::High : Drive::Low); }
  void set(bool l) { level = l; out->drive(id, l ? Drive::High : Drive::Low); }
};
}  // namespace

struct Top : sc_module {
  // --- A..E: half duplex, frame level -----------------------------------------------
  Net line{"line"};
  r::Rs485Transceiver m{"m", part(r::Part::LTC2855)};
  r::Rs485Transceiver s1{"s1", part(r::Part::ADM2682E)};
  r::Rs485Transceiver s2{"s2", part(r::Part::ADM2491E)};
  SerialEndpoint em{"em", ep()}, es1{"es1", ep()}, es2{"es2", ep()};
  // --- F: full duplex ---------------------------------------------------------------
  Net down{"down"}, up{"up"};
  r::Rs485Transceiver fm{"fm", part(r::Part::LTC2855, true)};
  r::Rs485Transceiver fs{"fs", part(r::Part::ADM2682E, true)};
  SerialEndpoint efm{"efm", ep()}, efs{"efs", ep()};
  // --- G: signal level ----------------------------------------------------------------
  Net sline{"sline"}, da{"da"}, ra{"ra"}, db{"db"}, rb{"rb"}, dea{"dea"};
  r::Rs485Transceiver ga{"ga", part(r::Part::LTC2855)};
  r::Rs485Transceiver gb{"gb", part(r::Part::ADM2682E)};
  SerialEndpoint ega{"ega", ep()}, egb{"egb", ep()};
  Pin pin_de{"pin_de", false};
  // --- H: idle terminated line ----------------------------------------------------------
  Net tline{"tline"}, tro{"tro"}, bline{"bline"}, bro{"bro"};
  r::Rs485Transceiver ta{"ta", [] { auto p = part(r::Part::ADM2491E); p.core.external_termination = true; return p; }()};
  r::Rs485Transceiver tb{"tb", [] { auto p = part(r::Part::ADM2491E); p.core.external_termination = true;
                                    p.core.failsafe_bias = true; return p; }()};
  // --- I: three LTC2855 terminations ------------------------------------------------------
  Net iline{"iline"};
  r::Rs485Transceiver i1{"i1", [] { auto p = part(r::Part::LTC2855); p.core.te = true; return p; }()};
  r::Rs485Transceiver i2{"i2", [] { auto p = part(r::Part::LTC2855); p.core.te = true; return p; }()};
  r::Rs485Transceiver i3{"i3", part(r::Part::LTC2855)};

  SC_HAS_PROCESS(Top);
  explicit Top(sc_module_name n) : sc_module(n) {
    for (auto* x : {&m, &s1, &s2}) { x->ab(line); x->yz(line); }
    em.tx_frame.bind(m.di_frame);   m.ro_frame.bind(em.rx_frame);
    es1.tx_frame.bind(s1.di_frame); s1.ro_frame.bind(es1.rx_frame);
    es2.tx_frame.bind(s2.di_frame); s2.ro_frame.bind(es2.rx_frame);

    fm.yz(down); fs.ab(down); fs.yz(up); fm.ab(up);
    efm.tx_frame.bind(fm.di_frame); fm.ro_frame.bind(efm.rx_frame);
    efs.tx_frame.bind(fs.di_frame); fs.ro_frame.bind(efs.rx_frame);

    ga.ab(sline); ga.yz(sline); gb.ab(sline); gb.yz(sline);
    ega.vcp_txd(da); ga.di(da); ga.ro(ra); ega.vcp_rxd(ra);
    egb.vcp_txd(db); gb.di(db); gb.ro(rb); egb.vcp_rxd(rb);
    pin_de.out(dea); ga.de(dea);
    gb.set_de(false);

    ta.ab(tline); ta.ro(tro);
    tb.ab(bline); tb.ro(bro);

    for (auto* x : {&i1, &i2, &i3}) { x->ab(iline); x->yz(iline); }

    for (auto* x : {&m, &s1, &s2, &fm, &fs, &ga, &gb, &ta, &tb, &i1, &i2, &i3})
      x->set_event_sink([](const dt::obs::Event& e) { g_ev.push_back({e.source, e.type, e.data}); });
    SC_THREAD(run);
  }

  void clear() { for (auto* e : {&em, &es1, &es2}) e->clear_received(); }
  void send_from(r::Rs485Transceiver& x, SerialEndpoint& e, const std::string& s) {
    x.set_de(true);
    wait(1, SC_US);
    e.send(s);
    while (!e.tx_idle()) wait(1, SC_US);
    x.set_de(false);
    wait(20, SC_US);
  }

  void run() {
    wait(10, SC_US);
    // --- A: request, reply, echo -----------------------------------------------------------
    CHECK(m.half_duplex() && s2.half_duplex() && !fm.half_duplex());
    send_from(m, em, "PING");
    CHECK(es1.received() == "PING");
    CHECK(es2.received() == "PING");
    CHECK(em.received() == "PING");          // RE low while sending: own echo
    send_from(s1, es1, "OK");
    CHECK(em.received() == "PINGOK");
    CHECK(es2.received() == "PINGOK");
    CHECK(es1.received() == "PINGOK");
    CHECK_EQ(em.rx_errors() + es1.rx_errors() + es2.rx_errors(), 0u);
    CHECK(!m.driver_on() && !s1.driver_on());

    // --- B: DE dropped in the middle of the last character ---------------------------------
    clear();
    m.set_de(true);
    wait(1, SC_US);
    em.send("AB");
    wait(sc_time(1.5 * kChar_s, SC_SEC));   // 'B' started 43 us (5 bit times) ago
    m.set_de(false);
    wait(200, SC_US);
    CHECK(es1.received() == std::string("A\xF2"));   // 'B' = 0x42, bits 4..7 undriven -> 1
    CHECK(es2.received() == es1.received());
    CHECK_EQ(count("m", "de_early_release"), 1);

    // --- C: collision -------------------------------------------------------------------------
    clear();
    m.set_de(true);
    s1.set_de(true);
    wait(1, SC_US);
    em.send("X");
    es1.send("Y");
    wait(200, SC_US);
    m.set_de(false);
    s1.set_de(false);
    CHECK(s2.core().collisions() >= 1u);
    CHECK(es2.rx_errors() >= 1u);
    CHECK(count("s2", "collision") >= 1);

    // --- D: LTC2855 from shutdown ---------------------------------------------------------------
    clear();
    m.set_re_n(true);                        // DE=0, RE=1, TE=0: shutdown after 100 ns
    wait(5, SC_US);
    CHECK(m.core().in_shutdown_at(sc_time_stamp().to_seconds()));
    m.set_de(true);
    em.send("WV");                           // start bit at once: driver needs 8 us
    while (!em.tx_idle()) wait(1, SC_US);
    m.set_de(false);
    wait(20, SC_US);
    CHECK(es1.received() == "V");
    CHECK(em.received().empty());            // receiver off: no echo
    CHECK_EQ(count("m", "de_late"), 1);
    m.set_re_n(false);

    // --- E: ADM2491E without VDD2 -------------------------------------------------------------
    clear();
    s2.set_bus_power(false);
    send_from(m, em, "Z");
    CHECK(es2.received().empty());
    CHECK(es1.received() == "Z");
    s2.set_de(true);
    wait(1, SC_US);
    CHECK(!s2.driver_on());
    es2.send("Q");
    wait(200, SC_US);
    s2.set_de(false);
    CHECK(es1.received() == "Z");            // nothing reached the line
    CHECK_EQ(count("s2", "de_late"), 1);
    s2.set_bus_power(true);
    send_from(s2, es2, "Q");
    CHECK(es1.received() == "ZQ");

    // --- F: full duplex ---------------------------------------------------------------------------
    efm.send("REQ");
    efs.send("ANS");                         // at the same time, other pair
    wait(500, SC_US);
    CHECK(efs.received() == "REQ");
    CHECK(efm.received() == "ANS");          // no own echo on full duplex
    CHECK_EQ(fm.core().collisions() + fs.core().collisions(), 0u);

    // --- G: signal level --------------------------------------------------------------------------
    pin_de.set(true);
    wait(1, SC_US);
    CHECK(ga.driver_on());
    ega.send("HI");
    CHECK(egb.wait_for("HI", sc_time(1, SC_MS)));
    CHECK(ega.received() == "HI");           // echo at signal level too
    pin_de.set(false);
    wait(5, SC_US);
    CHECK(!ga.driver_on());
    CHECK(sline.state() == dt::common::NetState::Floating);
    gb.set_de(true);
    wait(1, SC_US);
    egb.send("YO");
    CHECK(ega.wait_for("HIYO", sc_time(1, SC_MS)));
    gb.set_de(false);
    CHECK_EQ(ega.rx_errors() + egb.rx_errors(), 0u);

    // --- H: idle terminated line --------------------------------------------------------------------
    CHECK(ta.ro_state() == r::RxOut::Indeterminate);
    CHECK(tro.state() == dt::common::NetState::Low);       // indeterminate shown low by default
    CHECK(count("ta", "rx_indeterminate") >= 1);
    CHECK(tb.ro_state() == r::RxOut::High);                // bias resistors: idle reads 1
    CHECK(bro.state() == dt::common::NetState::High);

    // --- I: termination count ---------------------------------------------------------------------------
    CHECK_EQ(i3.terminations_on_line(), 2u);
    CHECK_EQ(count("i1", "termination_count"), 0);
    i3.set_te(true);
    wait(99, SC_US);
    CHECK_EQ(i3.terminations_on_line(), 2u);               // tRTEN = 100 us
    wait(2, SC_US);
    CHECK_EQ(i3.terminations_on_line(), 3u);
    CHECK(count("i3", "termination_count") >= 1);
    const Ev* tc = last("i3", "termination_count");
    CHECK(tc && tc->data.at("count") == "3");

    sc_stop();
  }
};

int sc_main(int, char*[]) {
  Top top("top");
  sc_start(1, SC_SEC);
  return mt::run_all_already_run();
}
