// SPDX-License-Identifier: Apache-2.0
// Modular ADC core front ends (ADC UG 683596): sequencer CSR + sample store. The converter
// itself (inputs, reference, temperature sensor) is in the device (DeviceServices::adc_code).
#define SC_INCLUDE_DYNAMIC_PROCESSES
#include "dt/fpga/max10/blocks.hpp"

#include <sstream>
#include <stdexcept>

namespace dt::fpga::max10 {

using namespace sc_core;

// ------------------------------------------------------------------ sample store
IpMax10AdcSampleStore::IpMax10AdcSampleStore(sc_module_name n, const Params& p)
    : RegBlock32(n, 0x200, p_f64(p, "latency_ns", 0.0)) {}

void IpMax10AdcSampleStore::reset() {
  for (auto& s : slots_) s = 0;
  ier_ = true; eop_ = false;
  update_irq();
}

void IpMax10AdcSampleStore::update_irq() {
  const bool lvl = ier_ && eop_;
  set_irq(lvl);
}

void IpMax10AdcSampleStore::store(const std::vector<uint16_t>& s) {
  for (size_t i = 0; i < s.size() && i < 64; ++i) slots_[i] = s[i] & 0xFFFu;
  eop_ = true;
  update_irq();
}

bool IpMax10AdcSampleStore::reg_read(uint32_t off, uint32_t& v, bool) {
  if (off < 0x100) v = slots_[off / 4];
  else if (off == IER) v = ier_ ? 1u : 0u;
  else if (off == ISR) v = eop_ ? 1u : 0u;
  else v = 0;   // rest of the window: reserved, reads 0
  return true;
}

bool IpMax10AdcSampleStore::reg_write(uint32_t off, uint32_t v, uint8_t be) {
  if (!(be & 1u)) return true;
  if (off == IER) ier_ = v & 1u;
  else if (off == ISR && (v & 1u)) eop_ = false;   // write 1 to clear
  update_irq();
  return true;
}

// ------------------------------------------------------------------ sequencer
IpMax10AdcSequencer::IpMax10AdcSequencer(sc_module_name n, const Params& p)
    : RegBlock32(n, 0x8, p_f64(p, "latency_ns", 0.0)) {
  adc_ = static_cast<unsigned>(p_u64(p, "adc", 0));
  store_id_ = p_str(p, "sample_store", "");
  rate_hz_ = p_f64(p, "sample_rate_hz", 1e6);
  tsd_rate_hz_ = p_f64(p, "tsd_sample_rate_hz", 50e3);
  recal_s_ = p_f64(p, "recal_time_s", 1e-3);
  std::stringstream ss(p_str(p, "slots", "0"));
  std::string item;
  while (std::getline(ss, item, ',')) {
    if (item.empty()) continue;
    unsigned ch = 0;
    try { ch = static_cast<unsigned>(std::stoul(item, nullptr, 0)); }
    catch (...) { throw std::invalid_argument("ip_max10_adc_sequencer: slots must be channel numbers, e.g. \"0,1,17\""); }
    if (ch > 17) throw std::invalid_argument("ip_max10_adc_sequencer: channel " + item + " > 17 (0 ANAIN, 1-16 ADCIN, 17 TSD)");
    slots_.push_back(ch);
  }
  if (slots_.empty() || slots_.size() > 64) throw std::invalid_argument("ip_max10_adc_sequencer: 1..64 slots");
  if (rate_hz_ <= 0 || tsd_rate_hz_ <= 0) throw std::invalid_argument("ip_max10_adc_sequencer: sample rates must be > 0");
  SC_THREAD(run_thread);
}

void IpMax10AdcSequencer::start_of_simulation() {
  if (!dev_) return;
  for (auto* b : dev_->blocks(image_)) {
    auto* s = dynamic_cast<IpMax10AdcSampleStore*>(b);
    if (s && (store_id_.empty() || store_id_ == s->basename())) { store_ = s; break; }
  }
  if (!store_)
    SC_REPORT_WARNING("max10", (std::string(name()) + ": no ip_max10_adc_sample_store '" + store_id_ +
                                "' in this image, samples are dropped").c_str());
}

void IpMax10AdcSequencer::reset() {
  run_ = false; stop_req_ = false; mode_ = Continuous;
  reset_ev_.notify(SC_ZERO_TIME);
}

bool IpMax10AdcSequencer::reg_read(uint32_t off, uint32_t& v, bool) {
  if (off != CMD) { v = 0; return true; }
  v = (run_ ? 1u : 0u) | (mode_ << 1);
  return true;
}

bool IpMax10AdcSequencer::reg_write(uint32_t off, uint32_t v, uint8_t be) {
  if (off != CMD || !(be & 1u)) return true;
  if (!run_) mode_ = (v >> 1) & 7u;                // mode is ignored while RUN is set
  if ((v & 1u) && !run_) { run_ = true; stop_req_ = false; start_ev_.notify(SC_ZERO_TIME); }
  else if (!(v & 1u) && run_) stop_req_ = true;    // RUN reads 1 until the sequence ends
  return true;
}

void IpMax10AdcSequencer::run_thread() {
  for (;;) {
    while (!run_) wait(start_ev_);
    if (!dev_) { run_ = false; continue; }
    if (mode_ == Recalibrate) {
      wait(sc_time(recal_s_, SC_SEC), reset_ev_);
      run_ = false;
      continue;
    }
    bool aborted = false;
    while (run_ && !aborted) {
      std::vector<uint16_t> s;
      for (unsigned ch : slots_) {
        wait(sc_time(1.0 / (ch == 17 ? tsd_rate_hz_ : rate_hz_), SC_SEC), reset_ev_);
        if (!run_ || !live()) { aborted = true; break; }
        s.push_back(dev_->adc_code(adc_, ch));
      }
      if (aborted) break;
      ++seq_count_;
      if (store_) store_->store(s);
      if (mode_ == SingleCycle || stop_req_) break;
    }
    run_ = false;
    stop_req_ = false;
  }
}

}  // namespace dt::fpga::max10
