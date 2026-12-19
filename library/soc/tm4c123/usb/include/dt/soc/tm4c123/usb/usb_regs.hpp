// SPDX-License-Identifier: Apache-2.0
// TM4C123GH6PM USB0 (Mentor MUSB-derived OTG controller) register map.
// Offsets/bits: TI SVD (tm4c123x 0.9.2) and TivaWare hw_usb.h agree. Registers are
// 8- or 16-bit wide at byte offsets; drivers use HWREGB/HWREGH/HWREG on them.
// Reset values: datasheet from memory (MEM), see VERI_SAYFASI_NOTLARI.md.
#pragma once

#include <cstdint>

namespace dt::soc::tm4c123::usb {

constexpr uint32_t kBase = 0x40050000u;
constexpr unsigned kIrq = 44;
constexpr uint32_t kWindowSize = 0x1000;
constexpr unsigned kEndpoints = 8;      // EP0 + 7 IN + 7 OUT
constexpr unsigned kFifoRamBytes = 2048;

enum : uint32_t {
  FADDR = 0x00, POWER = 0x01, TXIS = 0x02, RXIS = 0x04, TXIE = 0x06, RXIE = 0x08, IS = 0x0A, IE = 0x0B,
  FRAME = 0x0C, EPIDX = 0x0E, TEST = 0x0F, FIFO0 = 0x20, DEVCTL = 0x60, CCONF = 0x61,
  TXFIFOSZ = 0x62, RXFIFOSZ = 0x63, TXFIFOADD = 0x64, RXFIFOADD = 0x66,
  CONTIM = 0x7A, VPLEN = 0x7B, FSEOF = 0x7D, LSEOF = 0x7E,
  TXFUNCADDR0 = 0x80,                      // host-mode address block 0x80..0xBF (storage)
  CSRL0 = 0x102, CSRH0 = 0x103, COUNT0 = 0x108, TYPE0 = 0x10A, NAKLMT = 0x10B,
  EP_BASE = 0x100, EP_STRIDE = 0x10,       // EPn block at 0x100 + 0x10 * n (n = 1..7):
  EP_TXMAXP = 0x0, EP_TXCSRL = 0x2, EP_TXCSRH = 0x3, EP_RXMAXP = 0x4, EP_RXCSRL = 0x6, EP_RXCSRH = 0x7,
  EP_RXCOUNT = 0x8, EP_TXTYPE = 0xA, EP_TXINTERVAL = 0xB, EP_RXTYPE = 0xC, EP_RXINTERVAL = 0xD,
  RQPKTCOUNT1 = 0x304, RXDPKTBUFDIS = 0x340, TXDPKTBUFDIS = 0x342,
  EPC = 0x400, EPCRIS = 0x404, EPCIM = 0x408, EPCISC = 0x40C, DRRIS = 0x410, DRIM = 0x414, DRISC = 0x418,
  GPCS = 0x41C, VDC = 0x430, VDCRIS = 0x434, VDCIM = 0x438, VDCISC = 0x43C,
  IDVRIS = 0x444, IDVIM = 0x448, IDVISC = 0x44C, DMASEL = 0x450, PP = 0xFC0,
};

enum : uint8_t {
  POWER_ISOUP = 0x80, POWER_SOFTCONN = 0x40, POWER_RESET = 0x08, POWER_RESUME = 0x04, POWER_SUSPEND = 0x02,
  POWER_PWRDNPHY = 0x01,
  IS_DISCON = 0x20, IS_CONN = 0x10, IS_SOF = 0x08, IS_RESET = 0x04, IS_RESUME = 0x02, IS_SUSPEND = 0x01,
  DEVCTL_DEV = 0x80, DEVCTL_FSDEV = 0x40, DEVCTL_VBUS_VALID = 0x18, DEVCTL_HOST = 0x04, DEVCTL_SESSION = 0x01,
  FIFOSZ_DPB = 0x10, FIFOSZ_SIZE_M = 0x0F,
  // EP0 control/status (device mode)
  CSRL0_SETENDC = 0x80, CSRL0_RXRDYC = 0x40, CSRL0_STALL = 0x20, CSRL0_SETEND = 0x10, CSRL0_DATAEND = 0x08,
  CSRL0_STALLED = 0x04, CSRL0_TXRDY = 0x02, CSRL0_RXRDY = 0x01, CSRH0_FLUSH = 0x01,
  // IN (TX) endpoints
  TXCSRL_CLRDT = 0x40, TXCSRL_STALLED = 0x20, TXCSRL_STALL = 0x10, TXCSRL_FLUSH = 0x08, TXCSRL_UNDRN = 0x04,
  TXCSRL_FIFONE = 0x02, TXCSRL_TXRDY = 0x01,
  TXCSRH_AUTOSET = 0x80, TXCSRH_ISO = 0x40, TXCSRH_MODE = 0x20, TXCSRH_DMAEN = 0x10, TXCSRH_FDT = 0x08,
  TXCSRH_DMAMOD = 0x04,
  // OUT (RX) endpoints
  RXCSRL_CLRDT = 0x80, RXCSRL_STALLED = 0x40, RXCSRL_STALL = 0x20, RXCSRL_FLUSH = 0x10, RXCSRL_DATAERR = 0x08,
  RXCSRL_OVER = 0x04, RXCSRL_FULL = 0x02, RXCSRL_RXRDY = 0x01,
  RXCSRH_AUTOCL = 0x80, RXCSRH_ISO = 0x40, RXCSRH_DMAEN = 0x20, RXCSRH_DISNYET = 0x10, RXCSRH_DMAMOD = 0x08,
  GPCS_DEVMODOTG = 0x02, GPCS_DEVMOD = 0x01,
};

// Reset values (MEM).
constexpr uint16_t RESET_TXIE = 0xFFFF, RESET_RXIE = 0xFFFE;
constexpr uint8_t RESET_IE = 0x06, RESET_POWER = 0x20, RESET_CONTIM = 0x5C, RESET_VPLEN = 0x3C,
                  RESET_FSEOF = 0x77, RESET_LSEOF = 0x72, RESET_GPCS = 0x01;
constexpr uint32_t RESET_PP = 0x000010D0;  // ECNT 0x10, OTG, PHY (MEM, B-10)

}  // namespace dt::soc::tm4c123::usb
