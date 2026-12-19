// SystemC scenario test: UARTs behind the common BusRouter, a CPU-like initiator
// doing what TivaWare driver code does, the ICDI virtual COM port endpoint in test
// mode, signal-level wiring between two UARTs, and the pty / tcp host bridges.
#include <systemc>
#include <tlm>
#include <tlm_utils/simple_initiator_socket.h>

#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <termios.h>
#include <unistd.h>

#include <chrono>
#include <cstdio>
#include <string>
#include <thread>

#include "dt/common/bus_router.hpp"
#include "dt/common/net.hpp"
#include "dt/serial/serial_endpoint.hpp"
#include "dt/soc/tm4c123/uart/uart_sc.hpp"
#include "mini_test.hpp"

using namespace sc_core;
namespace U = dt::soc::tm4c123::uart;

// Host-side helpers: the kernel moves pty/socket bytes asynchronously, so the test
// gives it real (wall-clock) time; the simulation itself runs much faster than real time.
static void settle() { std::this_thread::sleep_for(std::chrono::milliseconds(20)); }
static std::string read_host(int fd, size_t want, bool sock) {
  std::string r;
  for (int i = 0; i < 100 && r.size() < want; ++i) {
    char b[16];
    const ssize_t n = sock ? ::recv(fd, b, sizeof b, MSG_DONTWAIT) : ::read(fd, b, sizeof b);
    if (n > 0) r.append(b, static_cast<size_t>(n));
    else std::this_thread::sleep_for(std::chrono::milliseconds(2));
  }
  return r;
}

// Stand-in for the GPIO pad mux (the real one is library/soc/tm4c123/gpio): when
// `routed`, UART TX drives the pad net and the pad level feeds UART RX; when not
// (AFSEL/PCTL not set by the firmware), the pad is HiZ.
struct PadStub : sc_module {
  sc_in<bool> uart_tx{"uart_tx"};
  sc_out<bool> uart_rx{"uart_rx"};
  dt::common::NetPort tx_pad{"tx_pad"}, rx_pad{"rx_pad"};
  bool routed = false;
  int id_ = -1;
  SC_HAS_PROCESS(PadStub);
  explicit PadStub(sc_module_name n) : sc_module(n) { SC_THREAD(run); }
  void start_of_simulation() override { id_ = tx_pad->register_driver("pa1_stub"); }
  void run() {
    while (true) {
      tx_pad->drive(id_, !routed ? dt::common::Drive::HiZ
                                 : (uart_tx.read() ? dt::common::Drive::High : dt::common::Drive::Low));
      uart_rx.write(routed ? rx_pad->level() : true);
      wait(uart_tx.value_changed_event() | rx_pad->value_changed_event() | kick);
    }
  }
  sc_event kick;
};

constexpr uint64_t kU1 = 0x4000D000;
constexpr uint64_t kU0 = 0x4000C000, kU2 = 0x4000E000, kU3 = 0x4000F000, kU4 = 0x40010000, kU5 = 0x40011000;

struct Cpu : sc_module {
  tlm_utils::simple_initiator_socket<Cpu> bus{"bus"};
  sc_signal<bool>* irq0 = nullptr;
  sc_signal<bool>* clk_en0 = nullptr;
  sc_signal<bool>* reset2 = nullptr;
  dt::serial::SerialEndpoint* vcp = nullptr;
  dt::serial::SerialEndpoint* vcp_pty = nullptr;
  dt::serial::SerialEndpoint* vcp_tcp = nullptr;
  dt::serial::SerialEndpoint* vcp_net = nullptr;
  PadStub* pads = nullptr;
  bool done = false;
  SC_HAS_PROCESS(Cpu);
  explicit Cpu(sc_module_name n) : sc_module(n) { SC_THREAD(run); }

  tlm::tlm_response_status st = tlm::TLM_OK_RESPONSE;
  uint32_t rd(uint64_t a, unsigned len = 4) {
    unsigned char b[4] = {};
    tlm::tlm_generic_payload gp;
    sc_time d = SC_ZERO_TIME;
    dt::common::make_access(gp, tlm::TLM_READ_COMMAND, a, b, len);
    bus->b_transport(gp, d);
    st = gp.get_response_status();
    return static_cast<uint32_t>(dt::common::load_le(b, len));
  }
  void wr(uint64_t a, uint32_t v, unsigned len = 4) {
    unsigned char b[4];
    dt::common::store_le(b, len, v);
    tlm::tlm_generic_payload gp;
    sc_time d = SC_ZERO_TIME;
    dt::common::make_access(gp, tlm::TLM_WRITE_COMMAND, a, b, len);
    bus->b_transport(gp, d);
    st = gp.get_response_status();
  }
  uint32_t dbg_rd(uint64_t a) {
    unsigned char b[4] = {};
    tlm::tlm_generic_payload gp;
    dt::common::make_access(gp, tlm::TLM_READ_COMMAND, a, b, 4);
    bus->transport_dbg(gp);
    return static_cast<uint32_t>(dt::common::load_le(b, 4));
  }
  // Same register sequence as a TivaWare-style driver (datasheet init steps, ch. 14.4):
  // disable, divisor = round(64 * clk / (16 * baud)), LCRH (latches divisor), enable.
  void uart_init(uint64_t base, double clk, double baud, uint32_t lcrh = (3u << 5)) {
    wr(base + U::CTL, rd(base + U::CTL) & ~U::CTL_UARTEN);
    const uint32_t div = static_cast<uint32_t>(((clk * 8) / baud + 1) / 2);
    wr(base + U::IBRD, div / 64);
    wr(base + U::FBRD, div % 64);
    wr(base + U::LCRH, lcrh | U::LCRH_FEN);
    wr(base + U::CTL, U::CTL_UARTEN | U::CTL_TXE | U::CTL_RXE);
  }
  void put(uint64_t base, const std::string& s) {
    for (char c : s) {
      while (rd(base + U::FR) & U::FR_TXFF) wait(1, SC_US);
      wr(base + U::DR, static_cast<uint8_t>(c));
    }
  }
  std::string drain(uint64_t base) {
    std::string r;
    while (!(rd(base + U::FR) & U::FR_RXFE)) r.push_back(static_cast<char>(rd(base + U::DR) & 0xFF));
    return r;
  }

  void run() {
    // --- clock gating (RCGCUART bit 0 = 0) -> bus error ---------------------------------
    rd(kU0 + U::CTL);
    CHECK(st == tlm::TLM_GENERIC_ERROR_RESPONSE);
    clk_en0->write(true);
    wait(SC_ZERO_TIME);
    CHECK_EQ(rd(kU0 + U::CTL), 0x300u);
    CHECK(st == tlm::TLM_OK_RESPONSE);
    CHECK_EQ(rd(kU0 + U::PERIPHID2, 1), 0x18u);

    // --- polled transmit at 115200 from an 80 MHz system clock -------------------------
    uart_init(kU0, 80e6, 115200);
    CHECK_EQ(rd(kU0 + U::IBRD), 43u);
    CHECK_EQ(rd(kU0 + U::FBRD), 26u);
    const sc_time t0 = sc_time_stamp();
    put(kU0, "Hello\r\n");
    CHECK(vcp->wait_for("Hello\r\n", sc_time(2, SC_MS)));
    const double took = (sc_time_stamp() - t0).to_seconds();
    CHECK_NEAR(took, 7 * 10 / 115200.0, 5e-6);  // 7 characters, 8N1
    CHECK_NEAR(vcp->line_baud(), 115200, 100);

    // --- interrupt-driven receive (RX + receive time-out), echo -------------------------
    wr(kU0 + U::IM, U::INT_RX | U::INT_RT);
    vcp->send("ping");
    std::string got;
    while (got.size() < 4) {
      if (!irq0->read()) wait(sc_time(5, SC_MS), irq0->posedge_event());
      if (!irq0->read()) break;
      const uint32_t mis = rd(kU0 + U::MIS);
      CHECK(mis & U::INT_RT);  // 4 chars < 8 (1/2 level): only the time-out fires
      wr(kU0 + U::ICR, mis);
      got += drain(kU0);
    }
    CHECK_STR(got, "ping");
    put(kU0, got);
    CHECK(vcp->wait_for("ping", sc_time(2, SC_MS)));

    // --- byte access to DR, reserved offset, debug read has no side effects -------------
    wr(kU0 + U::DR, 'B', 1);
    CHECK(st == tlm::TLM_OK_RESPONSE);
    CHECK(vcp->wait_for("pingB", sc_time(1, SC_MS)));
    CHECK_EQ(rd(kU0 + 0x050), 0u);
    CHECK(st == tlm::TLM_OK_RESPONSE);
    wr(kU0 + U::IM, 0);
    vcp->send("Q");
    wait(200, SC_US);
    CHECK_EQ(dbg_rd(kU0 + U::DR), static_cast<uint32_t>('Q'));
    CHECK_EQ(dbg_rd(kU0 + U::DR), static_cast<uint32_t>('Q'));
    CHECK_EQ(rd(kU0 + U::DR), static_cast<uint32_t>('Q'));  // real read pops it
    CHECK(rd(kU0 + U::FR) & U::FR_RXFE);

    // --- wrong baud from the PC side shows up as an error / garbage ---------------------
    vcp->send_frame(dt::serial::make_frame('Z', 9600));
    wait(2, SC_MS);
    const uint32_t e = rd(kU0 + U::DR);
    CHECK((e & 0xFF) != 'Z' || (e & U::DR_FE));
    drain(kU0);

    // --- signal level: UART2 TX pin -> UART3 RX pin -----------------------------------
    uart_init(kU2, 80e6, 57600);
    uart_init(kU3, 80e6, 57600);
    put(kU2, "SIG");
    wait(1, SC_MS);
    CHECK_STR(drain(kU3), "SIG");
    uart_init(kU3, 80e6, 115200);  // receiver at the wrong speed
    put(kU2, "U");
    wait(1, SC_MS);
    const uint32_t s = rd(kU3 + U::DR);
    CHECK((s & 0xFF) != 'U' || (s & U::DR_FE));
    drain(kU3);
    // reset line (SRUART bit 2)
    reset2->write(true);
    wait(1, SC_US);
    reset2->write(false);
    wait(1, SC_US);
    CHECK_EQ(rd(kU2 + U::CTL), 0x300u);
    CHECK_EQ(rd(kU2 + U::IBRD), 0u);

    // --- signal level through board nets (LaunchPad PA0/PA1 style) -------------------
    uart_init(kU1, 80e6, 115200);
    put(kU1, "lost");                 // pads not routed: nothing reaches the ICDI
    wait(1, SC_MS);
    CHECK_STR(vcp_net->received(), "");
    CHECK_EQ(vcp_net->rx_errors(), 0u);  // weak pull-up keeps the line idle
    pads->routed = true;
    pads->kick.notify(SC_ZERO_TIME);
    wait(10, SC_US);
    put(kU1, "NET");
    CHECK(vcp_net->wait_for("NET", sc_time(1, SC_MS)));
    vcp_net->send("yo");
    wait(1, SC_MS);
    CHECK_STR(drain(kU1), "yo");

    // --- pty bridge: a host program talks to UART4 -------------------------------------
    uart_init(kU4, 80e6, 115200);
    int fd = ::open(vcp_pty->pty_path().c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
    CHECK(fd >= 0);
    if (fd >= 0) {
      termios tio{};
      tcgetattr(fd, &tio);
      cfmakeraw(&tio);
      tcsetattr(fd, TCSANOW, &tio);
      CHECK_EQ(::write(fd, "AB", 2), 2);
      settle();
      wait(5, SC_MS);
      CHECK_STR(drain(kU4), "AB");
      put(kU4, "ok");
      wait(2, SC_MS);
      CHECK_STR(read_host(fd, 2, false), "ok");
      ::close(fd);
    }

    // --- tcp bridge: a socket client talks to UART5 ------------------------------------
    uart_init(kU5, 80e6, 9600);
    int c = ::socket(AF_INET, SOCK_STREAM, 0);
    sockaddr_in a{};
    a.sin_family = AF_INET;
    a.sin_port = htons(static_cast<uint16_t>(vcp_tcp->host_port()));
    inet_pton(AF_INET, "127.0.0.1", &a.sin_addr);
    CHECK_EQ(::connect(c, reinterpret_cast<sockaddr*>(&a), sizeof a), 0);
    CHECK_EQ(::send(c, "T1", 2, 0), 2);
    settle();
    wait(10, SC_MS);  // 2 chars at 9600 = 2.1 ms
    CHECK(vcp_tcp->host_connected());
    CHECK_STR(drain(kU5), "T1");
    put(kU5, "R");
    wait(3, SC_MS);
    CHECK_STR(read_host(c, 1, true), "R");
    ::close(c);

    done = true;
    sc_stop();
  }
};

int sc_main(int, char**) {
  int events = 0, warns = 0;
  dt::obs::Hub::instance().add_sink([&](const dt::obs::Event& e) {
    ++events;
    if (e.data.count("level") && e.data.at("level") == "warn") {
      ++warns;
      std::printf("  warn %.6f %s %s\n", e.time_s, e.source.c_str(), e.type.c_str());
    }
  });
  dt::common::BusRouter bus("bus");
  U::Params p0; p0.index = 0;
  U::Uart uart0("uart0", p0);
  U::Params p1; p1.index = 1;
  U::Uart uart1("uart1", p1);
  U::Params p2; p2.index = 2;
  U::Uart uart2("uart2", p2);
  U::Params p3; p3.index = 3;
  U::Uart uart3("uart3", p3);
  U::Params p4; p4.index = 4;
  U::Uart uart4("uart4", p4);
  U::Params p5; p5.index = 5;
  U::Uart uart5("uart5", p5);
  bus.map(kU0, U::kWindowSize, uart0.bus, "uart0");
  bus.map(kU1, U::kWindowSize, uart1.bus, "uart1");
  bus.map(kU2, U::kWindowSize, uart2.bus, "uart2");
  bus.map(kU3, U::kWindowSize, uart3.bus, "uart3");
  bus.map(kU4, U::kWindowSize, uart4.bus, "uart4");
  bus.map(kU5, U::kWindowSize, uart5.bus, "uart5");

  dt::common::ClockRate sysclk("sysclk_hz");
  sysclk.write(80e6);
  for (U::Uart* u : {&uart0, &uart1, &uart2, &uart3, &uart4, &uart5}) u->sysclk_hz.bind(sysclk);
  dt::common::Signal clk_en0("clk_en0"), irq0("irq0"), line23("line23");
  dt::common::ResetLine reset2("reset2");
  uart0.clk_en.bind(clk_en0);
  uart0.irq.bind(irq0);
  uart2.reset.bind(reset2);
  uart2.tx.bind(line23);
  uart3.rx.bind(line23);

  dt::serial::SerialEndpoint vcp("vcp");  // EK-TM4C123GXL ICDI virtual COM port, test mode
  uart0.tx_frame.bind(vcp.rx_frame);
  vcp.tx_frame.bind(uart0.rx_frame);
  dt::serial::EndpointParams pp;
  pp.mode = "pty";
  dt::serial::SerialEndpoint vcp_pty("vcp_pty", pp);
  uart4.tx_frame.bind(vcp_pty.rx_frame);
  vcp_pty.tx_frame.bind(uart4.rx_frame);
  dt::serial::EndpointParams tp;
  tp.mode = "tcp";
  tp.tcp_port = 0;
  tp.baud = 9600;
  dt::serial::SerialEndpoint vcp_tcp("vcp_tcp", tp);
  uart5.tx_frame.bind(vcp_tcp.rx_frame);
  vcp_tcp.tx_frame.bind(uart5.rx_frame);

  // Interactive mode: realtime pacing keeps simulated time <= wall-clock time.
  dt::serial::EndpointParams rp;
  rp.mode = "pty";
  rp.realtime = true;
  rp.pty_link = "/tmp/dt_test_uart_rt";
  dt::serial::SerialEndpoint vcp_rt("vcp_rt", rp);  // left unconnected on purpose

  // ICDI VCP at signal level on board nets, behind a pad-mux stand-in.
  dt::common::Net pa0("pa0"), pa1("pa1");
  dt::common::Signal u1tx("u1tx"), u1rx("u1rx");
  PadStub pads("pads");
  uart1.tx.bind(u1tx);
  uart1.rx.bind(u1rx);
  pads.uart_tx.bind(u1tx);
  pads.uart_rx.bind(u1rx);
  pads.tx_pad.bind(pa1);
  pads.rx_pad.bind(pa0);
  dt::serial::SerialEndpoint vcp_net("vcp_net");
  vcp_net.vcp_txd.bind(pa0);
  vcp_net.vcp_rxd.bind(pa1);

  Cpu cpu("cpu");
  cpu.vcp_net = &vcp_net;
  cpu.pads = &pads;
  cpu.bus.bind(bus.target);
  cpu.irq0 = &irq0;
  cpu.clk_en0 = &clk_en0;
  cpu.reset2 = &reset2;
  cpu.vcp = &vcp;
  cpu.vcp_pty = &vcp_pty;
  cpu.vcp_tcp = &vcp_tcp;

  const auto w0 = std::chrono::steady_clock::now();
  sc_start(sc_time(1, SC_SEC));
  const double wall = std::chrono::duration<double>(std::chrono::steady_clock::now() - w0).count();
  CHECK(cpu.done);
  CHECK(wall + 2e-3 >= sc_time_stamp().to_seconds());       // paced to real time
  CHECK(::access("/tmp/dt_test_uart_rt", F_OK) == 0);       // symlink to the pty slave
  CHECK(events > 0);
  std::printf("simulated %s, %d events (%d warnings)\n", sc_time_stamp().to_string().c_str(), events, warns);
  return mt::run_all_already_run();
}
