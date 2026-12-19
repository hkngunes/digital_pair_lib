// SPDX-License-Identifier: Apache-2.0
#include "dt/fpga/max10/max10_block.hpp"

#include <algorithm>
#include <cstring>
#include <fstream>

namespace dt::fpga::max10 {

using namespace sc_core;

// ------------------------------------------------------------------ FlashCtrl
void FlashCtrl::init(const std::vector<Sector>& s, uint64_t total, unsigned page, Timing t) {
  sectors_ = s;
  mem_.assign(total, 0xFF);           // erased flash reads 1s
  ufm_ = dt::fpga::max10::ufm_bytes(s);
  page_ = page;
  t_ = t;
  control_ = 0xFFFFFFFFu;
  busy_until_ = 0; busy_kind_ = 0;
  rs_ = ws_ = es_ = false;
}

uint32_t FlashCtrl::status(double now) const {
  uint32_t v = 0xFFFFFC00u;           // bits 31:10 read as 1s
  if (now < busy_until_) v |= busy_kind_ & 3u;
  if (rs_) v |= 1u << 2;
  if (ws_) v |= 1u << 3;
  if (es_) v |= 1u << 4;
  // sp: sectors that are not user flash are read/program protected (fixed by the IP).
  for (const Sector& s : sectors_)
    if (s.use != SectorUse::Ufm) v |= 1u << (4 + s.id);
  return v;
}

bool FlashCtrl::writable(uint64_t a) const {
  const Sector* s = sector_at(sectors_, a);
  if (!s || s->use != SectorUse::Ufm) return false;
  return ((control_ >> (22 + s->id)) & 1u) == 0;   // wp bit 23 + (id-1)
}

double FlashCtrl::write_control(uint32_t v, double now) {
  const double st = stall(now);
  const uint32_t wp = v & (0x1Fu << 23);
  control_ = (control_ & ~(0x1Fu << 23)) | wp;
  const unsigned se = (v >> 20) & 7u;
  const uint32_t pe = v & 0xFFFFFu;
  if (st > 0) {                       // erase addresses are taken only in IDLE (UFM UG)
  } else if (se != 7u && se != 0u) {
    const Sector* s = sector_by_id(sectors_, se);
    es_ = s && s->use == SectorUse::Ufm && ((control_ >> (22 + se)) & 1u) == 0;
    if (es_) std::fill(mem_.begin() + s->start, mem_.begin() + s->start + s->size, 0xFF);
    busy_until_ = now + t_.sector_erase_s;
    busy_kind_ = 1;
  } else if (pe != 0xFFFFFu) {
    const uint64_t a = uint64_t(pe) * 4u;           // pe = 32-bit word address (M-11)
    es_ = a < mem_.size() && writable(a);
    if (es_) {
      const uint64_t p0 = a - a % page_;
      std::fill(mem_.begin() + p0, mem_.begin() + p0 + page_, 0xFF);
    }
    busy_until_ = now + t_.page_erase_s;
    busy_kind_ = 1;
  }
  control_ |= 0xF07FFFFFu;            // pe/se read back as all 1s once taken (M-11)
  return 0.0;
}

double FlashCtrl::read(uint64_t a, uint8_t* p, unsigned len, double now) {
  const double st = stall(now);
  peek(a, p, len);
  rs_ = a + len <= ufm_;
  return st;
}

void FlashCtrl::peek(uint64_t a, uint8_t* p, unsigned len) const {
  for (unsigned i = 0; i < len; ++i) p[i] = a + i < mem_.size() ? mem_[a + i] : 0xFF;
}

double FlashCtrl::program(uint64_t a, const uint8_t* p, const uint8_t* be, unsigned be_len, unsigned len, double now) {
  const double st = stall(now);
  ws_ = true;
  for (unsigned i = 0; i < len; ++i)
    if (!writable(a + i)) ws_ = false;
  if (ws_)
    for (unsigned i = 0; i < len; ++i)
      if (!be || be_len == 0 || be[i % be_len]) mem_[a + i] &= p[i];   // flash programs 1 -> 0 only
  const double t = t_.program_word_s * ((len + 3) / 4);
  busy_until_ = now + st + t;
  busy_kind_ = 2;
  return st + t;
}

bool FlashCtrl::load(const std::string& f) {
  std::ifstream in(f, std::ios::binary);
  if (!in) return false;
  std::vector<uint8_t> d((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
  if (d.size() > ufm_) throw std::invalid_argument("max10: flash file '" + f + "' is " + std::to_string(d.size()) +
                                                   " bytes, user flash is " + std::to_string(ufm_));
  std::copy(d.begin(), d.end(), mem_.begin());
  return true;
}

bool FlashCtrl::save(const std::string& f) const {
  std::ofstream out(f, std::ios::binary);
  if (!out) return false;
  out.write(reinterpret_cast<const char*>(mem_.data()), static_cast<std::streamsize>(ufm_));
  return bool(out);
}

// ------------------------------------------------------------------ RegBlock32
RegBlock32::RegBlock32(sc_module_name n, uint64_t window, double latency_ns)
    : IpBlock(n), socket("socket"), window_(window), latency_(latency_ns, SC_NS) {
  socket.register_b_transport(this, &RegBlock32::b_transport);
  socket.register_transport_dbg(this, &RegBlock32::transport_dbg);
  SC_METHOD(irq_writer);
  sensitive << irq_ev_;
  dont_initialize();
}

void RegBlock32::set_irq(bool level) {
  if (level == irq_want_) return;
  irq_want_ = level;
  irq_ev_.notify(SC_ZERO_TIME);
}

void RegBlock32::irq_writer() { dt::common::write_if_bound(irq, irq_want_); }

unsigned RegBlock32::access(tlm::tlm_generic_payload& gp, bool debug, sc_time* delay) {
  const uint64_t a = gp.get_address();
  const unsigned len = gp.get_data_length();
  unsigned char* p = gp.get_data_ptr();
  const unsigned char* be = gp.get_byte_enable_ptr();
  const unsigned bel = gp.get_byte_enable_length();
  if (len == 0 || gp.get_streaming_width() < len) { gp.set_response_status(tlm::TLM_BURST_ERROR_RESPONSE); return 0; }
  if (a + len > window_) { gp.set_response_status(tlm::TLM_ADDRESS_ERROR_RESPONSE); return 0; }
  if (!usable()) { gp.set_response_status(tlm::TLM_GENERIC_ERROR_RESPONSE); return 0; }
  if (debug && gp.is_write()) { gp.set_response_status(tlm::TLM_COMMAND_ERROR_RESPONSE); return 0; }
  for (uint64_t w = a & ~3ull; w < a + len; w += 4) {
    const uint32_t off = static_cast<uint32_t>(w);
    uint8_t lanes = 0;
    uint32_t v = 0;
    for (unsigned l = 0; l < 4; ++l) {
      const uint64_t b = w + l;
      if (b < a || b >= a + len) continue;
      const unsigned i = static_cast<unsigned>(b - a);
      if (be && bel && !be[i % bel]) continue;
      lanes |= uint8_t(1u << l);
      if (gp.is_write()) v |= uint32_t(p[i]) << (8 * l);
    }
    if (!lanes) continue;
    if (delay && !debug) *delay += sc_time(extra_delay_s(gp.is_write(), off), SC_SEC);
    if (gp.is_read()) {
      uint32_t r = 0;
      if (!reg_read(off, r, !debug && (lanes & 1u))) { gp.set_response_status(tlm::TLM_ADDRESS_ERROR_RESPONSE); return 0; }
      for (unsigned l = 0; l < 4; ++l)
        if (lanes & (1u << l)) p[w + l - a] = static_cast<uint8_t>(r >> (8 * l));
    } else if (gp.is_write()) {
      if (!reg_write(off, v, lanes)) { gp.set_response_status(tlm::TLM_ADDRESS_ERROR_RESPONSE); return 0; }
    }
  }
  gp.set_response_status(tlm::TLM_OK_RESPONSE);
  return len;
}

void RegBlock32::b_transport(tlm::tlm_generic_payload& gp, sc_time& delay) {
  access(gp, false, &delay);
  delay += latency_;
}
unsigned RegBlock32::transport_dbg(tlm::tlm_generic_payload& gp) { return access(gp, true, nullptr); }

}  // namespace dt::fpga::max10

// ------------------------------------------------------------------ registry
#include "dt/fpga/max10/blocks.hpp"

namespace dt::fpga::max10 {

void register_max10_blocks(dt::fpga::BlockRegistry& r) {
  if (r.has("ip_max10_dual_boot")) return;
  r.add("ip_avalon_pio", [](const char* n, const Params& p) { return std::make_unique<IpAvalonPio>(n, p); });
  r.add("ip_avalon_uart", [](const char* n, const Params& p) { return std::make_unique<IpAvalonUart>(n, p); });
  r.add("ip_max10_onchip_flash", [](const char* n, const Params& p) { return std::make_unique<IpMax10OnchipFlash>(n, p); });
  r.add("ip_max10_onchip_flash_csr",
        [](const char* n, const Params& p) { return std::make_unique<IpMax10OnchipFlashCsr>(n, p); });
  r.add("ip_max10_adc_sequencer", [](const char* n, const Params& p) { return std::make_unique<IpMax10AdcSequencer>(n, p); });
  r.add("ip_max10_adc_sample_store",
        [](const char* n, const Params& p) { return std::make_unique<IpMax10AdcSampleStore>(n, p); });
  r.add("ip_max10_dual_boot", [](const char* n, const Params& p) { return std::make_unique<IpMax10DualBoot>(n, p); });
}

}  // namespace dt::fpga::max10
