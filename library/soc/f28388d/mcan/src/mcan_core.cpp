// SPDX-License-Identifier: Apache-2.0
#include "dt/soc/f28388d/mcan/mcan_core.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace dt::soc::f28388d::mcan {

namespace {
std::string hex(uint32_t v, int digits = 8) {
  char b[16];
  std::snprintf(b, sizeof b, "0x%0*X", digits, v);
  return b;
}
uint32_t size_mask(unsigned size) { return size >= 4 ? 0xFFFFFFFFu : ((1u << (8 * size)) - 1u); }
unsigned popcount(uint32_t v) { unsigned n = 0; while (v) { v &= v - 1; ++n; } return n; }
}  // namespace

Core::Core(const Config& cfg) : cfg_(cfg), clock_hz_(cfg.clock_hz), ram_(kMsgRamBytes, 0), pub_(cfg.name) {}

void Core::emit(Ps t, const std::string& type, std::map<std::string, std::string> d, dt::obs::Level l) {
  if (pub_.enabled(l)) pub_.emit(to_s(t), type, std::move(d), l);
}

void Core::reset(Ps now) {
  now_ = now;
  std::fill(ram_.begin(), ram_.end(), 0);  // MCANSS memory init at reset [MC-2]
  ecc_.clear();
  ss_ctrl_ = ss_ie_ = ss_irs_ = ss_ext_presc_ = 0;
  eoi_wait_[0] = eoi_wait_[1] = false;
  dbtp_ = RESET_DBTP; test_ = 0; rwd_ = 0; cccr_ = RESET_CCCR; nbtp_ = RESET_NBTP; tscc_ = 0;
  tocc_ = RESET_TOCC; psr_ = RESET_PSR; tdcr_ = 0; ir_ = ie_ = ils_ = ile_ = 0;
  gfc_ = sidfc_ = xidfc_ = 0; xidam_ = RESET_XIDAM; hpms_ = 0; ndat_[0] = ndat_[1] = 0;
  rxfc_[0] = rxfc_[1] = 0; rxbc_ = rxesc_ = txbc_ = txesc_ = 0;
  txbrp_ = txbto_ = txbcf_ = txbtie_ = txbcie_ = txefc_ = cancel_req_ = 0;
  tec_ = rec_ = cel_ = 0;
  rxf_[0] = rxf_[1] = txef_ = Fifo{};
  tx_fifo_get_ = tx_fifo_put_ = 0;
  tsc_epoch_ = now; tsc_wraps_ = 0;
  tx_buf_ = lb_buf_ = -1;
  participating_ = flagged_ = false;
  recover_at_ = lb_end_ = kNever;
  emit(now, "reset", {});
  update_candidate(now);
  update_irq(now);
}

void Core::set_clock_hz(double hz, Ps now) {
  if (hz == clock_hz_) return;
  clock_hz_ = hz;
  emit(now, "clock_change", {{"clock_hz", std::to_string(hz)}});
  update_candidate(now);
}

double Core::nominal_bit_time_s() const {
  if (clock_hz_ <= 0) return 0;
  const unsigned brp = ((nbtp_ & NBTP_NBRP_M) >> NBTP_NBRP_S) + 1;
  const unsigned tq = 3 + ((nbtp_ & NBTP_NTSEG1_M) >> NBTP_NTSEG1_S) + (nbtp_ & NBTP_NTSEG2_M);
  return brp * tq / clock_hz_;
}

double Core::data_bit_time_s() const {
  if (clock_hz_ <= 0) return 0;
  const unsigned brp = ((dbtp_ & DBTP_DBRP_M) >> DBTP_DBRP_S) + 1;
  const unsigned tq = 3 + ((dbtp_ & DBTP_DTSEG1_M) >> DBTP_DTSEG1_S) + ((dbtp_ & DBTP_DTSEG2_M) >> DBTP_DTSEG2_S);
  return brp * tq / clock_hz_;
}

// ---------------------------------------------------------------------------------
// Timestamp counter: TSS = 1 counts nominal bit times / (TCP + 1); TSS = 2 (external,
// MCANSS counter) and TSS = 0 keep it at 0 [MC-7].
Ps Core::tsc_tick_ps() const {
  if ((tscc_ & TSCC_TSS_M) != 1) return 0;
  const double t = nominal_bit_time_s() * (((tscc_ & TSCC_TCP_M) >> TSCC_TCP_S) + 1);
  return t > 0 ? to_ps(t) : 0;
}

uint16_t Core::timestamp(Ps now) const {
  const Ps tick = tsc_tick_ps();
  if (!tick || now < tsc_epoch_) return 0;
  return uint16_t(((now - tsc_epoch_) / tick) & 0xFFFF);
}

uint32_t Core::ram32(uint32_t a) const {
  if (a + 4 > kMsgRamBytes) return 0;
  return uint32_t(ram_[a]) | uint32_t(ram_[a + 1]) << 8 | uint32_t(ram_[a + 2]) << 16 | uint32_t(ram_[a + 3]) << 24;
}

void Core::ram_wr32(uint32_t a, uint32_t v) {
  if (a + 4 > kMsgRamBytes) {
    emit(now_, "msg_ram_access_failure", {{"address", hex(a, 4)}}, dt::obs::Level::Warn);
    raise(IR_MRAF, now_);
    return;
  }
  for (int k = 0; k < 4; ++k) ram_[a + k] = uint8_t(v >> (8 * k));
}

// ---------------------------------------------------------------------------------
uint32_t Core::txfqs() const {
  const unsigned d = ndtb(), q = tfqs();
  if (!q) return 0;
  if (txbc_ & TXBC_TFQM) {  // queue: first free buffer, FFL/FGI read 0 [MC-8]
    for (unsigned b = d; b < d + q; ++b)
      if (!((txbrp_ >> b) & 1u)) return b << TXFQS_TFQPI_S;
    return TXFQS_TFQF;
  }
  unsigned fill = 0;
  for (unsigned b = d; b < d + q; ++b) fill += (txbrp_ >> b) & 1u;
  return (q - fill) | (tx_fifo_get_ << TXFQS_TFGI_S) | (tx_fifo_put_ << TXFQS_TFQPI_S) | (fill == q ? TXFQS_TFQF : 0u);
}

uint32_t Core::fifo_status(unsigned n) const {
  const Fifo& f = rxf_[n];
  const unsigned size = (rxfc_[n] & RXFC_S_M) >> RXFC_S_S;
  return f.fill | (f.get << RXFS_GI_S) | (f.put << RXFS_PI_S) | (size && f.fill == size ? RXFS_F : 0u) |
         (f.lost ? RXFS_RFL : 0u);
}

uint32_t Core::reg_peek(uint32_t off) const {
  if (off < kMsgRamBytes) return ram32(off);
  if (off >= ECC_FIRST && off <= ECC_LAST) { auto it = ecc_.find(off); return it == ecc_.end() ? 0 : it->second; }
  switch (off) {
    case SS_PID: return RESET_SS_PID;
    case SS_CTRL: return ss_ctrl_;
    case SS_STAT: return SS_STAT_MEM_INIT_DONE | SS_STAT_ENABLE_FDOE;  // [MC-3]
    case SS_IRS: return ss_irs_;
    case SS_IE: return ss_ie_;
    case SS_IES: return ss_irs_ & ss_ie_;
    case SS_EXT_TS_PRESCALER: return ss_ext_presc_;
    case CREL: return RESET_CREL;
    case ENDN: return RESET_ENDN;
    case DBTP: return dbtp_;
    case TEST: return (cccr_ & CCCR_TEST) ? (test_ | TEST_RX) : 0;
    case RWD: return rwd_;
    case CCCR: return cccr_;
    case NBTP: return nbtp_;
    case TSCC: return tscc_;
    case TSCV: return timestamp(now_);
    case TOCC: return tocc_;
    case TOCV: return tocc_ >> 16;  // timeout counter not modelled [MC-7]
    case ECR: return std::min(tec_, 255u) | (std::min(rec_, 127u) << ECR_REC_S) | (rec_ >= 128 ? uint32_t(ECR_RP) : 0u) |
                     (cel_ << ECR_CEL_S);
    case PSR: return psr_;
    case TDCR: return tdcr_;
    case IR: return ir_;
    case IE: return ie_;
    case ILS: return ils_;
    case ILE: return ile_;
    case GFC: return gfc_;
    case SIDFC: return sidfc_;
    case XIDFC: return xidfc_;
    case XIDAM: return xidam_;
    case HPMS: return hpms_;
    case NDAT1: return ndat_[0];
    case NDAT2: return ndat_[1];
    case RXF0C: return rxfc_[0];
    case RXF0S: return fifo_status(0);
    case RXBC: return rxbc_;
    case RXF1C: return rxfc_[1];
    case RXF1S: return fifo_status(1);
    case RXESC: return rxesc_;
    case TXBC: return txbc_;
    case TXFQS: return txfqs();
    case TXESC: return txesc_;
    case TXBRP: return txbrp_;
    case TXBTO: return txbto_;
    case TXBCF: return txbcf_;
    case TXBTIE: return txbtie_;
    case TXBCIE: return txbcie_;
    case TXEFC: return txefc_;
    case TXEFS: {
      const unsigned size = (txefc_ & TXEFC_EFS_M) >> TXEFC_EFS_S;
      return txef_.fill | (txef_.get << TXEFS_EFGI_S) | (txef_.put << TXEFS_EFPI_S) |
             (size && txef_.fill == size ? TXEFS_EFF : 0u) | (txef_.lost ? TXEFS_TEFL : 0u);
    }
    default: return 0;  // RXF0A/RXF1A/TXBAR/TXBCR/TXEFA, EOI, ICS, IECS read 0
  }
}

uint32_t Core::peek(uint32_t off, unsigned size) const {
  if (size == 0 || size > 4 || (off & 3) + size > 4 || off >= kFrameBytes) return 0;
  return (reg_peek(off & ~3u) >> (8 * (off & 3))) & size_mask(size);
}

uint32_t Core::read(uint32_t off, unsigned size, Ps now) {
  now_ = std::max(now_, now);
  const uint32_t v = peek(off, size);
  const uint32_t reg = off & ~3u;
  auto covers = [off, size](unsigned byte) { return (off & 3) <= byte && byte < (off & 3) + size; };
  if (reg == PSR) {  // a read sets LEC/DLEC to 7 and clears RESI/RBRS/RFDF/PXE [MC-4]
    if (covers(0)) psr_ = (psr_ & ~PSR_LEC_M) | 7u;
    if (covers(1)) psr_ = (psr_ & ~(PSR_DLEC_M | PSR_RESI | PSR_RBRS | PSR_RFDF | PSR_PXE)) | (7u << PSR_DLEC_S);
  } else if (reg == ECR && covers(2)) {
    cel_ = 0;  // "reset by read access to CEL"
  }
  return v;
}

void Core::write(uint32_t off, uint32_t value, unsigned size, Ps now) {
  now_ = std::max(now_, now);
  if (size == 0 || size > 4 || (off & 3) + size > 4 || off >= kFrameBytes) {
    emit(now, "bad_access", {{"offset", hex(off, 4)}, {"size", std::to_string(size)}}, dt::obs::Level::Warn);
    return;
  }
  const unsigned sh = 8 * (off & 3);
  const uint32_t bm = size_mask(size) << sh;
  if (off < kMsgRamBytes) {  // message RAM: plain byte store
    for (unsigned k = 0; k < size; ++k) ram_[off + k] = uint8_t(value >> (8 * k));
    return;
  }
  emit(now, "register_write", {{"offset", hex(off, 4)}, {"value", hex(value)}, {"size", std::to_string(size)}},
       dt::obs::Level::Debug);
  reg_write(off & ~3u, (value << sh) & bm, bm, now);
}

bool Core::protected_ok(const char* reg, Ps now) {
  if ((cccr_ & (CCCR_INIT | CCCR_CCE)) == (CCCR_INIT | CCCR_CCE)) return true;
  emit(now, "config_ignored", {{"register", reg}, {"reason", "CCCR.INIT and CCCR.CCE must both be set"}},
       dt::obs::Level::Warn);
  return false;
}

void Core::reg_write(uint32_t off, uint32_t v, uint32_t bm, Ps now) {
  auto merge = [bm, v](uint32_t cur, uint32_t wmask) { return (cur & ~(bm & wmask)) | (v & bm & wmask); };
  if (off >= ECC_FIRST && off <= ECC_LAST) { ecc_[off] = merge(ecc_[off], 0xFFFFFFFFu); return; }
  switch (off) {
    case SS_CTRL: ss_ctrl_ = merge(ss_ctrl_, SS_CTRL_WMASK);
      if (ss_ctrl_ & SS_CTRL_EXT_TS_CNTR_EN) emit(now, "unsupported_feature", {{"feature", "external timestamp counter"}}, dt::obs::Level::Warn);
      return;
    case SS_ICS: ss_irs_ &= ~(v & bm & 1u); return;
    case SS_IRS: ss_irs_ |= (v & bm & 1u); return;
    case SS_IECS: ss_ie_ &= ~(v & bm & 1u); return;
    case SS_IE: ss_ie_ |= (v & bm & 1u); return;
    case SS_EXT_TS_PRESCALER: ss_ext_presc_ = merge(ss_ext_presc_, 0xFFFFFFu); return;
    case SS_EOI: {  // 1 = MCAN line 0, 2 = MCAN line 1 [MC-6]
      const uint32_t n = (v & bm) & 0xFF;
      if (n == 1 || n == 2) { eoi_wait_[n - 1] = false; update_irq(now); }
      return;
    }
    case CCCR: write_cccr(merge(cccr_, 0xFFFFu), now); return;
    case DBTP: if (protected_ok("DBTP", now)) dbtp_ = merge(dbtp_, DBTP_WMASK); return;
    case NBTP: if (protected_ok("NBTP", now)) nbtp_ = merge(nbtp_, 0xFFFFFF7Fu); return;
    case TEST:
      if (!(cccr_ & CCCR_TEST)) { emit(now, "config_ignored", {{"register", "TEST"}, {"reason", "CCCR.TEST = 0"}}, dt::obs::Level::Warn); return; }
      test_ = merge(test_, TEST_LBCK | TEST_TX_M);
      if (test_ & TEST_TX_M) emit(now, "unsupported_feature", {{"feature", "CAN TX pin control (TEST.TX)"}}, dt::obs::Level::Warn);
      update_candidate(now);
      return;
    case RWD: if (protected_ok("RWD", now)) rwd_ = merge(rwd_, 0xFF); return;
    case TSCC: if (protected_ok("TSCC", now)) { tscc_ = merge(tscc_, TSCC_TSS_M | TSCC_TCP_M); tsc_epoch_ = now; tsc_wraps_ = 0; } return;
    case TSCV: tsc_epoch_ = now; tsc_wraps_ = 0; return;  // any write resets the counter
    case TOCC:
      if (protected_ok("TOCC", now)) {
        tocc_ = merge(tocc_, 0xFFFF0007u);
        if (tocc_ & TOCC_ETOC) emit(now, "unsupported_feature", {{"feature", "timeout counter"}}, dt::obs::Level::Warn);
      }
      return;
    case TDCR: if (protected_ok("TDCR", now)) tdcr_ = merge(tdcr_, 0x7F7F); return;
    case IR: ir_ &= ~(v & bm); update_irq(now); return;
    case IE: ie_ = merge(ie_, IR_ALL); update_irq(now); return;
    case ILS: ils_ = merge(ils_, IR_ALL); update_irq(now); return;
    case ILE: ile_ = merge(ile_, ILE_EINT0 | ILE_EINT1); update_irq(now); return;
    case GFC: if (protected_ok("GFC", now)) gfc_ = merge(gfc_, 0x3F); return;
    case SIDFC: if (protected_ok("SIDFC", now)) sidfc_ = merge(sidfc_, SA_M | SIDFC_LSS_M); return;
    case XIDFC: if (protected_ok("XIDFC", now)) xidfc_ = merge(xidfc_, SA_M | XIDFC_LSE_M); return;
    case XIDAM: if (protected_ok("XIDAM", now)) xidam_ = merge(xidam_, 0x1FFFFFFF); return;
    case NDAT1: ndat_[0] &= ~(v & bm); return;  // write 1 clears
    case NDAT2: ndat_[1] &= ~(v & bm); return;
    case RXF0C: if (protected_ok("RXF0C", now)) rxfc_[0] = merge(rxfc_[0], SA_M | RXFC_S_M | RXFC_WM_M | RXFC_OM); return;
    case RXF1C: if (protected_ok("RXF1C", now)) rxfc_[1] = merge(rxfc_[1], SA_M | RXFC_S_M | RXFC_WM_M | RXFC_OM); return;
    case RXF0A: if (bm & 0xFF) fifo_ack(0, v & 0x3F, now); return;
    case RXF1A: if (bm & 0xFF) fifo_ack(1, v & 0x3F, now); return;
    case RXBC: if (protected_ok("RXBC", now)) rxbc_ = merge(rxbc_, SA_M); return;
    case RXESC: if (protected_ok("RXESC", now)) rxesc_ = merge(rxesc_, 0x777); return;
    case TXBC: if (protected_ok("TXBC", now)) txbc_ = merge(txbc_, SA_M | TXBC_NDTB_M | TXBC_TFQS_M | TXBC_TFQM); return;
    case TXESC: if (protected_ok("TXESC", now)) txesc_ = merge(txesc_, 0x7); return;
    case TXEFC: if (protected_ok("TXEFC", now)) txefc_ = merge(txefc_, SA_M | TXEFC_EFS_M | TXEFC_EFWM_M); return;
    case TXBTIE: txbtie_ = merge(txbtie_, 0xFFFFFFFFu); return;
    case TXBCIE: txbcie_ = merge(txbcie_, 0xFFFFFFFFu); return;
    case TXEFA:
      if (bm & 0xFF) {
        const unsigned size = (txefc_ & TXEFC_EFS_M) >> TXEFC_EFS_S;
        const unsigned ai = v & 0x1F;
        if (!size || ai >= size) return;
        const unsigned n = std::min(txef_.fill, (ai + size - txef_.get) % size + 1);
        txef_.fill -= n;
        txef_.get = (ai + 1) % size;
      }
      return;
    case TXBAR: {
      if (cccr_ & CCCR_CCE) { emit(now, "config_ignored", {{"register", "TXBAR"}, {"reason", "CCCR.CCE = 1"}}, dt::obs::Level::Warn); return; }
      uint32_t add = v & bm & tx_configured_mask() & ~txbrp_;
      const unsigned d = ndtb(), q = tfqs();
      if (q && !(txbc_ & TXBC_TFQM)) {  // Tx FIFO: buffers are added at the put index, in order
        uint32_t fifo_bits = 0;
        for (unsigned b = d; b < d + q; ++b) fifo_bits |= 1u << b;
        uint32_t want = add & fifo_bits, got = 0;
        add &= ~fifo_bits;
        while (want & (1u << tx_fifo_put_)) {
          got |= 1u << tx_fifo_put_;
          want &= ~(1u << tx_fifo_put_);
          tx_fifo_put_ = tx_fifo_put_ + 1 >= d + q ? d : tx_fifo_put_ + 1;
        }
        if (want) emit(now, "tx_fifo_add_ignored", {{"buffers", hex(want)}}, dt::obs::Level::Warn);
        add |= got;
      }
      txbto_ &= ~add;
      txbcf_ &= ~add;
      txbrp_ |= add;
      if (add) emit(now, "tx_request", {{"buffers", hex(add)}}, dt::obs::Level::Debug);
      update_candidate(now);
      return;
    }
    case TXBCR: {
      uint32_t c = v & bm & txbrp_;
      for (unsigned b = 0; b < 32; ++b) {
        if (!((c >> b) & 1u)) continue;
        if (int(b) == tx_buf_ || int(b) == lb_buf_) { cancel_req_ |= 1u << b; continue; }  // in flight
        tx_remove(b, now);
        txbcf_ |= 1u << b;
        if ((txbcie_ >> b) & 1u) raise(IR_TCF, now);
        emit(now, "tx_cancelled", {{"buffer", std::to_string(b)}});
      }
      update_candidate(now);
      return;
    }
    default: return;  // read-only or reserved
  }
}

void Core::write_cccr(uint32_t nv, Ps now) {
  const uint32_t old = cccr_;
  uint32_t v = (old & ~(CCCR_INIT | CCCR_CSR)) | (nv & (CCCR_INIT | CCCR_CSR));
  // CCE changes only while INIT is (and stays) set; protected bits only with CCE = 1.
  if ((old & CCCR_INIT) && (nv & CCCR_INIT)) v = (v & ~CCCR_CCE) | (nv & CCCR_CCE);
  if ((old & (CCCR_INIT | CCCR_CCE)) == (CCCR_INIT | CCCR_CCE)) v = (v & ~CCCR_PROTECTED) | (nv & CCCR_PROTECTED);
  else if ((nv ^ old) & CCCR_PROTECTED)
    emit(now, "config_ignored", {{"register", "CCCR"}, {"reason", "protected bits need INIT = CCE = 1"}}, dt::obs::Level::Warn);
  if (v & CCCR_CSR) v |= CCCR_INIT | CCCR_CSA;  // clock stop: acknowledged at once [MC-5]
  else v &= ~CCCR_CSA;
  if (!(v & CCCR_INIT)) v &= ~CCCR_CCE;          // leaving INIT clears CCE
  cccr_ = v;
  if ((v & CCCR_CCE) && !(old & CCCR_CCE)) {     // CCE set: these are reset
    hpms_ = 0;
    rxf_[0] = rxf_[1] = txef_ = Fifo{};
    txbrp_ = txbto_ = txbcf_ = cancel_req_ = 0;
    tx_fifo_get_ = tx_fifo_put_ = ndtb();
  }
  if (!(old & CCCR_INIT) && (v & CCCR_INIT)) {
    emit(now, "init", {{"state", "enter"}});
    lb_end_ = kNever; lb_buf_ = -1;
  }
  if ((old & CCCR_INIT) && !(v & CCCR_INIT)) {
    tx_fifo_get_ = std::max(tx_fifo_get_, ndtb());
    tx_fifo_put_ = std::max(tx_fifo_put_, ndtb());
    const double tb = nominal_bit_time_s();
    if (bus_off()) {
      recover_at_ = now + to_ps(129 * 11 * tb);
      emit(now, "bus_off_recovery_start", {{"until_s", std::to_string(to_s(recover_at_))}});
    } else {
      sync_at_ = now + to_ps(11 * tb);
    }
    emit(now, "bit_timing", {{"nominal_bitrate", std::to_string(tb > 0 ? 1.0 / tb : 0.0)},
                             {"data_bitrate", std::to_string(data_bit_time_s() > 0 ? 1.0 / data_bit_time_s() : 0.0)},
                             {"fd", (v & CCCR_FDOE) ? "1" : "0"}, {"brs", (v & CCCR_BRSE) ? "1" : "0"}});
  }
  update_candidate(now);
  update_irq(now);
}

// ---------------------------------------------------------------------------------
uint32_t Core::tx_configured_mask() const {
  const unsigned n = ndtb() + tfqs();
  return n >= 32 ? 0xFFFFFFFFu : ((1u << n) - 1u);
}

uint32_t Core::tx_elem_addr(unsigned buf) const {
  return (txbc_ & SA_M) + buf * (8 + elem_data_bytes(txesc_ & 7));
}

CanFrame Core::frame_from_buffer(unsigned buf) const {
  const uint32_t a = tx_elem_addr(buf);
  const uint32_t t0 = ram32(a), t1 = ram32(a + 4);
  CanFrame f;
  f.ide = t0 & E0_XTD;
  f.id = f.ide ? (t0 & E0_ID_M) : ((t0 >> E0_STD_ID_S) & 0x7FF);
  f.dlc = uint8_t((t1 & E1_DLC_M) >> E1_DLC_S);
  f.fdf = (t1 & E1_FDF) && (cccr_ & CCCR_FDOE);
  f.brs = f.fdf && (t1 & E1_BRS) && (cccr_ & CCCR_BRSE);
  f.rtr = !f.fdf && (t0 & E0_RTR);
  f.esi = f.fdf && ((t0 & E0_ESI) || error_passive());
  f.bit_time_s = nominal_bit_time_s();
  f.data_bit_time_s = f.brs ? data_bit_time_s() : 0.0;
  const unsigned have = elem_data_bytes(txesc_ & 7);
  for (unsigned k = 0; k < f.data_bytes(); ++k)
    f.data[k] = k < have ? ram_[std::min<uint32_t>(a + 8 + k, kMsgRamBytes - 1)] : 0xCC;  // padding [MC-8]
  return f;
}

bool Core::active(Ps now) const {
  return !(cccr_ & CCCR_INIT) && !bus_off() && now >= sync_at_ && nominal_bit_time_s() > 0;
}

bool Core::can_send() const {
  if ((cccr_ & CCCR_INIT) || bus_off() || nominal_bit_time_s() <= 0) return false;
  if (internal_loopback()) return true;
  return !(cccr_ & (CCCR_MON | CCCR_ASM));  // bus monitoring / restricted operation: no transmission
}

int Core::best_tx_buffer() const {
  uint32_t cand = txbrp_ & tx_configured_mask();
  const unsigned d = ndtb(), q = tfqs();
  if (q && !(txbc_ & TXBC_TFQM)) {  // Tx FIFO: only the element at the get index competes
    for (unsigned b = d; b < d + q; ++b) if (b != tx_fifo_get_) cand &= ~(1u << b);
  }
  int best = -1;
  uint32_t key = 0;
  for (unsigned b = 0; b < 32; ++b) {
    if (!((cand >> b) & 1u)) continue;
    const uint32_t k = frame_from_buffer(b).arbitration_key();
    if (best < 0 || k < key) { best = int(b); key = k; }  // lowest ID first, then lowest buffer
  }
  return best;
}

void Core::update_candidate(Ps now) {
  const int best = can_send() ? best_tx_buffer() : -1;
  if (internal_loopback()) {
    if (offered_buf_ >= 0) { offered_buf_ = -1; if (on_offer) on_offer(false, offered_frame_, false, now); }
    if (best >= 0 && lb_end_ == kNever) {
      lb_buf_ = best;
      lb_frame_ = frame_from_buffer(unsigned(best));
      lb_end_ = std::max(now, sync_at_) + to_ps(lb_frame_.time_until_crc_s() + 13 * lb_frame_.bit_time_s);
    }
    return;
  }
  if (best < 0) {
    if (offered_buf_ >= 0) { offered_buf_ = -1; if (on_offer) on_offer(false, offered_frame_, false, now); }
    return;
  }
  const CanFrame f = frame_from_buffer(unsigned(best));
  const bool passive = error_passive();
  if (best == offered_buf_ && f == offered_frame_ && f.bit_time_s == offered_frame_.bit_time_s &&
      f.data_bit_time_s == offered_frame_.data_bit_time_s && passive == offered_passive_)
    return;
  offered_buf_ = best;
  offered_frame_ = f;
  offered_passive_ = passive;
  if (on_offer) on_offer(true, f, passive, std::max(now, sync_at_));
}

void Core::tx_remove(unsigned b, Ps now) {
  txbrp_ &= ~(1u << b);
  cancel_req_ &= ~(1u << b);
  const unsigned d = ndtb(), q = tfqs();
  if (q && !(txbc_ & TXBC_TFQM) && b == tx_fifo_get_) {
    tx_fifo_get_ = tx_fifo_get_ + 1 >= d + q ? d : tx_fifo_get_ + 1;
    bool empty = true;
    for (unsigned k = d; k < d + q; ++k) if ((txbrp_ >> k) & 1u) empty = false;
    if (empty) raise(IR_TFE, now);
  }
}

void Core::store_tx_event(unsigned buf, const CanFrame& f, Ps now) {
  const unsigned size = (txefc_ & TXEFC_EFS_M) >> TXEFC_EFS_S;
  if (!size) return;
  if (txef_.fill >= size) {
    txef_.lost = true;
    raise(IR_TEFL, now);
    emit(now, "tx_event_lost", {{"buffer", std::to_string(buf)}}, dt::obs::Level::Warn);
    return;
  }
  const uint32_t a = (txefc_ & SA_M) + txef_.put * 8;
  const uint32_t t0 = ram32(tx_elem_addr(buf)), t1 = ram32(tx_elem_addr(buf) + 4);
  ram_wr32(a, (t0 & ~E0_ESI) | (f.esi ? E0_ESI : 0u));
  ram_wr32(a + 4, (t1 & (0xFFu << E1_MM_S)) | (1u << E1_ET_S) | (f.fdf ? E1_FDF : 0u) | (f.brs ? E1_BRS : 0u) |
                      (uint32_t(f.dlc) << E1_DLC_S) | sof_ts_);
  txef_.put = (txef_.put + 1) % size;
  ++txef_.fill;
  raise(IR_TEFN, now);
  const unsigned wm = (txefc_ & TXEFC_EFWM_M) >> TXEFC_EFWM_S;
  if (wm && txef_.fill == wm) raise(IR_TEFW, now);
  if (txef_.fill == size) raise(IR_TEFF, now);
}

void Core::tx_success(unsigned b, const CanFrame& f, Ps now) {
  if (tec_ > 0) --tec_;
  set_lec(FrameError::None, false);
  ++n_tx_;
  psr_ = (psr_ & ~PSR_ACT_M) | (1u << PSR_ACT_S);
  if ((txbrp_ >> b) & 1u) {
    const uint32_t t1 = ram32(tx_elem_addr(b) + 4);
    tx_remove(b, now);
    txbto_ |= 1u << b;
    if ((txbtie_ >> b) & 1u) raise(IR_TC, now);
    if (t1 & E1_EFC) store_tx_event(b, f, now);
  }
  emit(now, "tx_frame", {{"buffer", std::to_string(b)}, {"frame", f.to_string()}});
}

void Core::tx_failed(unsigned b, FrameError err, Ps now) {
  count_error(true, err, false, now);
  if ((cccr_ & CCCR_DAR) || ((cancel_req_ >> b) & 1u)) {  // single shot, or cancelled while in flight
    if ((txbrp_ >> b) & 1u) {
      tx_remove(b, now);
      txbcf_ |= 1u << b;
      if ((txbcie_ >> b) & 1u) raise(IR_TCF, now);
    }
  }
  emit(now, "tx_error", {{"buffer", std::to_string(b)}, {"lec", dt::can::error_name(err)},
                         {"tec", std::to_string(tec_)}}, dt::obs::Level::Warn);
}

// ---------------------------------------------------------------------------------
NodeReply Core::query(const CanFrame& f, Ps start) {
  participating_ = flagged_ = false;
  flag_err_ = FrameError::None;
  NodeReply r;
  if (!active(start) || internal_loopback()) return r;
  participating_ = true;
  auto flag = [&](FrameError e) {
    flagged_ = true; flag_err_ = e;
    r.error = true; r.error_active = !error_passive(); r.err = e;
  };
  if (f.fdf && !(cccr_ & CCCR_FDOE)) {  // FD frame while FD operation is off: form error
    flag(FrameError::Form);
    emit(start, "fd_frame_rejected", {{"frame", f.to_string()}, {"reason", "CCCR.FDOE = 0"}}, dt::obs::Level::Warn);
    return r;
  }
  const double mine = nominal_bit_time_s();
  const auto off = [&](double a, double b) { return b <= 0 || std::fabs(a - b) > cfg_.bitrate_tolerance * b; };
  if (off(mine, f.bit_time_s) || (f.fdf && f.brs && off(data_bit_time_s(), f.data_phase_bit_time_s()))) {
    flag(FrameError::Stuff);
    emit(start, "bitrate_mismatch", {{"own_bitrate", std::to_string(mine > 0 ? 1 / mine : 0.0)},
                                     {"frame_bitrate", std::to_string(f.bit_time_s > 0 ? 1 / f.bit_time_s : 0.0)}},
         dt::obs::Level::Warn);
    return r;
  }
  r.ack = !(cccr_ & CCCR_MON);
  return r;
}

void Core::frame_start(const CanFrame& f, bool own, bool lost, Ps start) {
  sof_ts_ = timestamp(start);
  if (own) { tx_buf_ = offered_buf_; return; }
  if (lost && offered_buf_ >= 0) {
    emit(start, "arbitration_lost", {{"buffer", std::to_string(offered_buf_)}, {"to", f.to_string()}}, dt::obs::Level::Debug);
    if (cccr_ & CCCR_DAR) {
      const unsigned b = unsigned(offered_buf_);
      tx_remove(b, start);
      txbcf_ |= 1u << b;
      if ((txbcie_ >> b) & 1u) raise(IR_TCF, start);
      offered_buf_ = -1;
      if (on_offer) on_offer(false, offered_frame_, false, start);
    }
  }
}

void Core::frame_end(const CanFrame& f, const FrameOutcome& o, bool own, Ps now) {
  now_ = std::max(now_, now);
  if (own) {
    offered_buf_ = -1;
    const int b = tx_buf_;
    tx_buf_ = -1;
    bool ok = o.ok;
    FrameError err = o.tx_error;
    if (loopback() && !ok && err == FrameError::Ack) { ok = true; err = FrameError::None; }  // external loopback
    if (b >= 0) { if (ok) tx_success(unsigned(b), f, now); else tx_failed(unsigned(b), err, now); }
    if (ok && loopback()) { ++n_rx_; receive(f, now); }
    update_error_state(now);
  } else if (participating_) {
    participating_ = false;
    const bool ok = !flagged_ && o.ok;
    if (ok) {
      if (rec_ > 127) rec_ = 120; else if (rec_ > 0) --rec_;
      set_lec(FrameError::None, false);
      psr_ = (psr_ & ~PSR_ACT_M) | (1u << PSR_ACT_S);
      if (f.fdf) psr_ |= PSR_RFDF | (f.brs ? PSR_RBRS : 0u) | (f.esi ? PSR_RESI : 0u);
      ++n_rx_;
      receive(f, now);
    } else {
      count_error(false, flagged_ ? flag_err_ : o.rx_error, false, now);
    }
    update_error_state(now);
  }
  update_candidate(now);
  update_irq(now);
}

void Core::set_lec(FrameError e, bool data_phase) {
  if (data_phase) psr_ = (psr_ & ~PSR_DLEC_M) | (uint32_t(e) << PSR_DLEC_S);
  else psr_ = (psr_ & ~PSR_LEC_M) | uint32_t(e);
}

void Core::count_error(bool tx, FrameError err, bool data_phase, Ps now) {
  if (tx) { if (!(err == FrameError::Ack && error_passive())) tec_ += 8; }  // CAN exception for passive ACK errors
  else if (rec_ < 255) ++rec_;
  set_lec(err, data_phase);
  if (cel_ == 255) raise(IR_ELO, now); else ++cel_;
  raise(data_phase ? IR_PED : IR_PEA, now);
  if (!tx) emit(now, "rx_error", {{"lec", dt::can::error_name(err)}, {"rec", std::to_string(rec_)}}, dt::obs::Level::Warn);
}

void Core::update_error_state(Ps now) {
  const uint32_t old = psr_;
  const bool ew = tec_ >= 96 || rec_ >= 96, ep = tec_ >= 128 || rec_ >= 128, bo = tec_ > 255;
  psr_ = (psr_ & ~(PSR_EW | PSR_EP)) | (ew ? uint32_t(PSR_EW) : 0u) | (ep ? uint32_t(PSR_EP) : 0u);
  if ((old ^ psr_) & PSR_EW) raise(IR_EW, now);
  if ((old ^ psr_) & PSR_EP) {
    raise(IR_EP, now);
    emit(now, ep ? "error_passive" : "error_active", {{"tec", std::to_string(tec_)}, {"rec", std::to_string(rec_)}}, dt::obs::Level::Warn);
  }
  if (bo && !(old & PSR_BO)) {
    psr_ |= PSR_BO;
    cccr_ |= CCCR_INIT;  // bus-off sets INIT
    lb_end_ = kNever;
    raise(IR_BO, now);
    emit(now, "bus_off", {{"tec", std::to_string(tec_)}}, dt::obs::Level::Error);
  }
}

// ---------------------------------------------------------------------------------
void Core::write_rx_element(uint32_t a, unsigned room, const CanFrame& f, uint32_t fidx, bool anmf, Ps now) {
  const uint32_t r0 = (f.ide ? (f.id & E0_ID_M) | E0_XTD : (f.id & 0x7FFu) << E0_STD_ID_S) | (f.rtr ? E0_RTR : 0u) |
                      (f.fdf && f.esi ? E0_ESI : 0u);
  const uint32_t r1 = sof_ts_ | (uint32_t(f.dlc & 0xF) << E1_DLC_S) | (f.brs ? E1_BRS : 0u) | (f.fdf ? E1_FDF : 0u) |
                      ((fidx & 0x7F) << E1_FIDX_S) | (anmf ? E1_ANMF : 0u);
  ram_wr32(a, r0);
  ram_wr32(a + 4, r1);
  const unsigned n = std::min(f.data_bytes(), room);  // data beyond the element size is not stored
  for (unsigned k = 0; k < n; k += 4) {
    uint32_t w = 0;
    for (unsigned j = 0; j < 4 && k + j < n; ++j) w |= uint32_t(f.data[k + j]) << (8 * j);
    ram_wr32(a + 8 + k, w);
  }
  (void)now;
}

bool Core::store_fifo(unsigned n, const CanFrame& f, uint32_t fidx, bool anmf, Ps now) {
  const unsigned size = (rxfc_[n] & RXFC_S_M) >> RXFC_S_S;
  Fifo& q = rxf_[n];
  if (!size) { emit(now, "rx_fifo_not_configured", {{"fifo", std::to_string(n)}}, dt::obs::Level::Warn); return false; }
  if (q.fill >= size) {
    if (!(rxfc_[n] & RXFC_OM)) {  // blocking mode: message lost
      q.lost = true;
      raise(n ? IR_RF1L : IR_RF0L, now);
      emit(now, "msg_lost", {{"fifo", std::to_string(n)}}, dt::obs::Level::Warn);
      return false;
    }
    q.get = (q.get + 1) % size;  // overwrite mode: the oldest element goes
    --q.fill;
  }
  const unsigned room = elem_data_bytes(n ? (rxesc_ >> RXESC_F1DS_S) & 7 : rxesc_ & 7);
  write_rx_element((rxfc_[n] & SA_M) + q.put * (8 + room), room, f, fidx, anmf, now);
  q.put = (q.put + 1) % size;
  ++q.fill;
  raise(n ? IR_RF1N : IR_RF0N, now);
  const unsigned wm = (rxfc_[n] & RXFC_WM_M) >> RXFC_WM_S;
  if (wm && q.fill == wm) raise(n ? IR_RF1W : IR_RF0W, now);
  if (q.fill == size) raise(n ? IR_RF1F : IR_RF0F, now);
  return true;
}

bool Core::store_buffer(unsigned idx, const CanFrame& f, uint32_t fidx, Ps now) {
  idx &= 0x3F;
  uint32_t& nd = ndat_[idx / 32];
  if ((nd >> (idx % 32)) & 1u) {  // NDAT set: buffer locked against updates
    emit(now, "rx_buffer_locked", {{"buffer", std::to_string(idx)}}, dt::obs::Level::Warn);
    return false;
  }
  const unsigned room = elem_data_bytes((rxesc_ >> RXESC_RBDS_S) & 7);
  write_rx_element((rxbc_ & SA_M) + idx * (8 + room), room, f, fidx, false, now);
  nd |= 1u << (idx % 32);
  raise(IR_DRX, now);
  return true;
}

void Core::fifo_ack(unsigned n, unsigned ai, Ps now) {
  const unsigned size = (rxfc_[n] & RXFC_S_M) >> RXFC_S_S;
  Fifo& q = rxf_[n];
  if (!size || ai >= size) return;
  const unsigned cnt = std::min(q.fill, (ai + size - q.get) % size + 1);
  q.fill -= cnt;
  q.get = (ai + 1) % size;
  (void)now;
}

bool Core::receive(const CanFrame& f, Ps now) {
  if (f.rtr && ((!f.ide && (gfc_ & GFC_RRFS)) || (f.ide && (gfc_ & GFC_RRFE)))) {
    emit(now, "rx_filtered", {{"frame", f.to_string()}, {"reason", "remote frame rejected (GFC)"}}, dt::obs::Level::Debug);
    return false;
  }
  auto deliver = [&](unsigned ec, unsigned idx, unsigned fidx, unsigned buf_idx) -> bool {
    bool stored = false;
    int fifo = -1;
    switch (ec) {
      case 1: fifo = 0; break;
      case 2: fifo = 1; break;
      case 3: emit(now, "rx_rejected", {{"frame", f.to_string()}, {"filter", std::to_string(fidx)}}, dt::obs::Level::Debug); return false;
      case 5: fifo = 0; break;
      case 6: fifo = 1; break;
      case 7: stored = store_buffer(buf_idx, f, fidx, now); break;
      default: break;  // 4: priority only [MC-10]
    }
    unsigned put = 0;
    if (fifo >= 0) { put = rxf_[fifo].put; stored = store_fifo(unsigned(fifo), f, fidx, false, now); }
    if (ec >= 4 && ec <= 6) {  // high priority message
      const uint32_t msi = fifo < 0 ? 0u : (stored ? 2u + unsigned(fifo) : 1u);
      hpms_ = (put & HPMS_BIDX_M) | (msi << HPMS_MSI_S) | ((fidx & 0x7F) << HPMS_FIDX_S) | (f.ide ? HPMS_FLST : 0u);
      raise(IR_HPM, now);
    }
    if (stored) emit(now, "rx_frame", {{"frame", f.to_string()}, {"filter", std::to_string(fidx)},
                                       {"to", ec == 7 ? "buffer " + std::to_string(buf_idx) : "fifo " + std::to_string(fifo)}});
    (void)idx;
    return stored;
  };
  if (!f.ide) {
    const unsigned lss = (sidfc_ & SIDFC_LSS_M) >> SIDFC_LSS_S;
    for (unsigned i = 0; i < lss && i < 128; ++i) {
      const uint32_t w = ram32((sidfc_ & SA_M) + 4 * i);
      const unsigned sft = w >> 30, sfec = (w >> 27) & 7, id1 = (w >> 16) & 0x7FF, id2 = w & 0x7FF;
      if (!sfec) continue;
      bool m = false;
      if (sfec == 7) m = f.id == id1;
      else if (sft == 0) m = id1 <= f.id && f.id <= id2;
      else if (sft == 1) m = f.id == id1 || f.id == id2;
      else if (sft == 2) m = (f.id & id2) == (id1 & id2);
      if (!m) continue;
      if (sfec == 7 && ((w >> 9) & 3)) {  // debug message handling
        emit(now, "unsupported_feature", {{"feature", "debug message filter (SFID2[10:9])"}}, dt::obs::Level::Warn);
        return false;
      }
      return deliver(sfec, i, i, w & 0x3F);
    }
  } else {
    const unsigned lse = (xidfc_ & XIDFC_LSE_M) >> XIDFC_LSE_S;
    for (unsigned i = 0; i < lse && i < 64; ++i) {
      const uint32_t f0 = ram32((xidfc_ & SA_M) + 8 * i), f1 = ram32((xidfc_ & SA_M) + 8 * i + 4);
      const unsigned efec = f0 >> 29, eft = f1 >> 30;
      const uint32_t id1 = f0 & 0x1FFFFFFF, id2 = f1 & 0x1FFFFFFF;
      if (!efec) continue;
      const uint32_t id = eft == 3 ? f.id : (f.id & xidam_);
      bool m = false;
      if (efec == 7) m = f.id == id1;
      else if (eft == 0 || eft == 3) m = id1 <= id && id <= id2;
      else if (eft == 1) m = id == id1 || id == id2;
      else m = (id & id2) == (id1 & id2);
      if (!m) continue;
      if (efec == 7 && ((f1 >> 9) & 3)) {
        emit(now, "unsupported_feature", {{"feature", "debug message filter (EFID2[10:9])"}}, dt::obs::Level::Warn);
        return false;
      }
      return deliver(efec, i, i, f1 & 0x3F);
    }
  }
  // No filter matched: global filter configuration.
  const unsigned anf = f.ide ? (gfc_ & GFC_ANFE_M) >> GFC_ANFE_S : (gfc_ & GFC_ANFS_M) >> GFC_ANFS_S;
  if (anf >= 2) {
    emit(now, "rx_filtered", {{"frame", f.to_string()}, {"reason", "no matching filter"}}, dt::obs::Level::Debug);
    return false;
  }
  const bool ok = store_fifo(anf, f, 0, true, now);
  if (ok) emit(now, "rx_frame", {{"frame", f.to_string()}, {"to", "fifo " + std::to_string(anf)}, {"filter", "none"}});
  return ok;
}

// ---------------------------------------------------------------------------------
Ps Core::next_deadline() const {
  Ps d = std::min(recover_at_, lb_end_);
  const Ps tick = tsc_tick_ps();
  if (tick) d = std::min(d, tsc_epoch_ + (tsc_wraps_ + 1) * 65536 * tick);
  return d;
}

void Core::advance(Ps now) {
  now_ = std::max(now_, now);
  if (recover_at_ != kNever && now >= recover_at_) {
    recover_at_ = kNever;
    tec_ = rec_ = 0;
    psr_ &= ~PSR_BO;
    raise(IR_BO, now);
    emit(now, "bus_off_recovered", {});
    update_error_state(now);
    sync_at_ = now;
  }
  if (lb_end_ != kNever && now >= lb_end_) {
    const CanFrame f = lb_frame_;
    const int b = lb_buf_;
    lb_end_ = kNever; lb_buf_ = -1;
    sof_ts_ = timestamp(now);
    if (b >= 0) tx_success(unsigned(b), f, now);
    ++n_rx_;
    receive(f, now);  // own frame through the internal loop
  }
  if (const Ps tick = tsc_tick_ps()) {
    const uint64_t wraps = now >= tsc_epoch_ ? (now - tsc_epoch_) / tick / 65536 : 0;
    if (wraps > tsc_wraps_) { tsc_wraps_ = wraps; raise(IR_TSW, now); }
  }
  update_candidate(now);
  update_irq(now);
}

void Core::raise(uint32_t bits, Ps now) {
  ir_ |= bits;
  update_irq(now);
}

void Core::update_irq(Ps now) {
  const uint32_t act = ir_ & ie_;
  const bool lv[2] = {(ile_ & ILE_EINT0) && (act & ~ils_), (ile_ & ILE_EINT1) && (act & ils_)};
  for (unsigned l = 0; l < 2; ++l) {
    if (lv[l] != line_[l]) {
      line_[l] = lv[l];
      emit(now, "irq_change", {{"line", std::to_string(l)}, {"level", lv[l] ? "1" : "0"}, {"ir", hex(ir_)}}, dt::obs::Level::Debug);
      if (on_line) on_line(l, lv[l]);
    }
    if (line_[l] && !eoi_wait_[l]) {  // one pulse, the next only after EOI [MC-6]
      eoi_wait_[l] = true;
      if (on_pie) on_pie(l);
    }
  }
}

int Core::attach(dt::can::BusCore& bus, const std::string& name) {
  dt::can::NodeHooks h;
  h.name = name;
  h.query = [this](const CanFrame& f, Ps s) { return query(f, s); };
  h.frame_start = [this](const CanFrame& f, bool own, bool lost, Ps s) { frame_start(f, own, lost, s); };
  h.frame_end = [this](const CanFrame& f, const FrameOutcome& o, bool own) { frame_end(f, o, own, o.end); };
  const int id = bus.attach(h);
  dt::can::BusCore* b = &bus;
  on_offer = [b, id](bool has, const CanFrame& f, bool passive, Ps at) {
    if (has) b->offer(id, f, at, passive); else b->withdraw(id);
  };
  return id;
}

}  // namespace dt::soc::f28388d::mcan
