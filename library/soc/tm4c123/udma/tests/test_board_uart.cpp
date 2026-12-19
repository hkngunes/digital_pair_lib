// SPDX-License-Identifier: Apache-2.0
// Board-level check with the real UART model (library/soc/tm4c123/uart): UART0 in loopback
// (UARTCTL.LBE), TX and RX both served by the uDMA in basic mode, the way TivaWare's
// uDMAChannelTransferSet + UARTDMAEnable(UART_DMA_TX | UART_DMA_RX) set it up.
// The UART model offers single (FIFO not empty / not full) requests [U-13], so they go to
// sreq[] and USEBURST stays off (TivaWare default). The done pulses are ORed with the UART
// interrupt into NVIC line 5, as on the chip.
#include <systemc>
#include <tlm_utils/simple_initiator_socket.h>
#include <tlm_utils/simple_target_socket.h>

#include <cstdio>
#include <cstring>
#include <vector>

#include "dt/common/bus_router.hpp"
#include "dt/soc/tm4c123/uart/uart_regs.hpp"
#include "dt/soc/tm4c123/uart/uart_sc.hpp"
#include "dt/soc/tm4c123/udma/udma_sc.hpp"
#include "mini_test.hpp"

using namespace sc_core;
namespace ud = dt::soc::tm4c123::udma;
namespace ur = dt::soc::tm4c123::uart;

constexpr uint64_t SRAM = 0x20000000, TABLE = 0x20000400, UART0 = 0x4000C000, UDMA = 0x400FF000;

struct Mem : sc_module {
  tlm_utils::simple_target_socket<Mem> socket;
  std::vector<uint8_t> m;
  Mem(sc_module_name n, size_t size) : sc_module(n), socket("socket"), m(size, 0) {
    socket.register_b_transport(this, &Mem::bt);
  }
  void bt(tlm::tlm_generic_payload& gp, sc_time&) {
    const uint64_t a = gp.get_address();
    if (a + gp.get_data_length() > m.size()) { gp.set_response_status(tlm::TLM_ADDRESS_ERROR_RESPONSE); return; }
    if (gp.is_read()) std::memcpy(gp.get_data_ptr(), &m[a], gp.get_data_length());
    else std::memcpy(&m[a], gp.get_data_ptr(), gp.get_data_length());
    gp.set_response_status(tlm::TLM_OK_RESPONSE);
  }
};

struct Master : sc_module {
  tlm_utils::simple_initiator_socket<Master> socket;
  explicit Master(sc_module_name n) : sc_module(n), socket("socket") {}
  void access(tlm::tlm_command c, uint64_t a, unsigned char* d) {
    tlm::tlm_generic_payload gp;
    dt::common::make_access(gp, c, a, d, 4);
    sc_time t = SC_ZERO_TIME; socket->b_transport(gp, t); wait(t + sc_time(62.5, SC_NS));
  }
  void wr(uint64_t a, uint32_t v) { unsigned char d[4]; dt::common::store_le(d, 4, v); access(tlm::TLM_WRITE_COMMAND, a, d); }
  uint32_t rd(uint64_t a) { unsigned char d[4] = {}; access(tlm::TLM_READ_COMMAND, a, d); return (uint32_t)dt::common::load_le(d, 4); }
};

struct Tb : sc_module {
  Master cpu{"cpu"};
  dt::common::BusRouter router{"router"};
  Mem sram{"sram", 0x8000};
  ur::Uart uart{"uart0"};
  ud::Udma dma{"udma"};
  dt::dma::IrqMerge irq5{"irq5", 3};
  dt::common::Signal rxreq{"rxreq"}, txreq{"txreq"}, rxdone{"rxdone"}, txdone{"txdone"}, uirq{"uirq"}, nvic5{"nvic5"};
  unsigned edges = 0;
  SC_HAS_PROCESS(Tb);
  explicit Tb(sc_module_name n) : sc_module(n) {
    cpu.socket.bind(router.target);
    dma.master.bind(router.target);
    router.map(SRAM, 0x8000, sram.socket, "sram");
    router.map(UART0, 0x1000, uart.bus, "uart0");
    router.map(UDMA, 0x1000, dma.bus, "udma");
    uart.dma_rx_req.bind(rxreq);
    uart.dma_tx_req.bind(txreq);
    uart.irq.bind(uirq);
    dma.sreq_port("uart0_rx").bind(rxreq);
    dma.sreq_port("uart0_tx").bind(txreq);
    dma.done_port("uart0_rx").bind(rxdone);
    dma.done_port("uart0_tx").bind(txdone);
    irq5.in[0].bind(uirq); irq5.in[1].bind(rxdone); irq5.in[2].bind(txdone);
    irq5.out.bind(nvic5);
    SC_THREAD(run);
    set_stack_size(512 * 1024);
    SC_METHOD(edge); sensitive << nvic5.posedge_event(); dont_initialize();
  }
  void edge() { ++edges; }
  void structure(unsigned ch, uint32_t srcend, uint32_t dstend, uint32_t ctl) {
    cpu.wr(TABLE + ch * 16 + 0, srcend);
    cpu.wr(TABLE + ch * 16 + 4, dstend);
    cpu.wr(TABLE + ch * 16 + 8, ctl);
  }
  void run() {
    const char msg[] = "Merhaba uDMA 123";  // 16 bytes
    for (unsigned i = 0; i < 16; i += 4) {
      uint32_t w; std::memcpy(&w, msg + i, 4); cpu.wr(SRAM + 0x1000 + i, w);
    }
    // UARTConfigSetExpClk(16 MHz, 115200, 8N1) + FIFO + loopback
    cpu.wr(UART0 + ur::CTL, 0);
    cpu.wr(UART0 + ur::IBRD, 8);
    cpu.wr(UART0 + ur::FBRD, 44);
    cpu.wr(UART0 + ur::LCRH, (3u << 5) | ur::LCRH_FEN);
    cpu.wr(UART0 + ur::CTL, ur::CTL_UARTEN | ur::CTL_TXE | ur::CTL_RXE | ur::CTL_LBE);
    // uDMA: enable, table, RX channel 8 (FIFO -> SRAM), TX channel 9 (SRAM -> FIFO), ARB 4
    cpu.wr(UDMA + ud::reg::CFG, 1);
    cpu.wr(UDMA + ud::reg::CTLBASE, TABLE);
    structure(8, UART0 + ur::DR, SRAM + 0x2000 + 15, 0x0C000000u /*src none, dst inc 8*/ | (2u << 14) | (15u << 4) | 1u);
    structure(9, SRAM + 0x1000 + 15, UART0 + ur::DR, 0xC0000000u /*dst none, src inc 8*/ | (2u << 14) | (15u << 4) | 1u);
    cpu.wr(UDMA + ud::reg::ENASET, (1u << 8) | (1u << 9));
    cpu.wr(UART0 + ur::DMACTL, 3);  // UARTDMAEnable(RX | TX)
    const sc_time t0 = sc_time_stamp();
    while (edges < 2 && sc_time_stamp() - t0 < sc_time(10, SC_MS)) wait(10, SC_US);
    wait(100, SC_US);
    std::printf("  16 bytes looped back in %.3f ms, %u NVIC-5 edges\n", (sc_time_stamp() - t0).to_seconds() * 1e3, edges);
    char got[17] = {};
    for (unsigned i = 0; i < 16; i += 4) { uint32_t w = cpu.rd(SRAM + 0x2000 + i); std::memcpy(got + i, &w, 4); }
    CHECK_STR(got, msg);
    CHECK(edges >= 2);  // TX complete and RX complete (each a done pulse on the UART vector)
    CHECK_EQ(cpu.rd(UDMA + ud::reg::ENASET) & 0x300u, 0u);
    CHECK_EQ(cpu.rd(UDMA + ud::reg::CHIS) & 0x300u, 0x300u);
    CHECK_EQ(cpu.rd(TABLE + 8 * 16 + 8) & 0x3FF7u, 0u);  // uDMAChannelModeGet(UART0RX) == STOP
    sc_stop();
  }
};

int sc_main(int, char*[]) {
  auto* tb = new Tb("tb");
  sc_start(50, SC_MS);
  (void)tb;
  return mt::run_all_already_run();
}
