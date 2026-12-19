// SPDX-License-Identifier: Apache-2.0
// dt::mon::Monitor - the simulator side of live monitoring.
//
// A SystemC module that, every 'tick' of simulated time:
//   * runs the commands the monitor process left in shared memory (button press, pause ...),
//   * if 1/sample_hz of wall time passed, copies every probe value into shared memory
//     (seqlock; the copy is the only cost the monitor adds to the simulation),
//   * paces simulated time to wall time when speed > 0 (1.0 = real time).
// The monitor process (gui/dt_monitor.py) runs on other cores and only reads the segment.
// Configuration: the board's monitor file (boards/<board>.monitor.yaml), next to the board file.
#pragma once

#include <systemc>
#include <tlm>
#include <tlm_utils/simple_initiator_socket.h>

#include <chrono>
#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include <yaml-cpp/yaml.h>

#include "dt/mon/probe.hpp"
#include "dt/mon/shm.hpp"

namespace dt::sim { class Board; }

namespace dt::mon {

struct Options {
  std::string board_yaml;      // the board file that was loaded
  std::string monitor_yaml;    // boards/<board>.monitor.yaml
  std::string library_dir;
  std::string shm_name;        // "" = monitor.shm or dt_monitor_<board>
  double sample_hz = -1;       // <0: from the monitor file (default 30)
  double speed = -1;           // <0: from the monitor file (default 1.0); 0 = as fast as possible
  bool start_paused = false;
  bool debug_halt = false;     // processors stop before their first instruction (debugger, README "Debug")
};

class Monitor : public sc_core::sc_module {
 public:
  SC_HAS_PROCESS(Monitor);
  Monitor(sc_core::sc_module_name n, dt::sim::Board& b, const Options& o);
  ~Monitor() override;

  // Call after Board::load and before sc_start: builds the probes (elaboration).
  void setup();
  // Call after sc_start returns.
  void finish();
  const std::string& shm_path() const { return shm_.path(); }
  double sampling_wall_s() const { return sample_ns_ * 1e-9; }
  uint64_t samples() const { return samples_; }

  // ---- used by ProbeContext / generic probes ----
  void add_channel(Channel c);
  void add_action(const std::string& comp, const std::string& name, std::function<void(const Args&)> fn);
  int add_ring(const std::string& comp, const std::string& name);
  void ring_write(int ring, const char* p, size_t n);
  bool debug_read32(const std::string& router, uint64_t addr, uint32_t& v);
  const YAML::Node& config() const { return cfg_; }
  // Debugger: freeze the simulation while cond() holds (called from a halted processor's
  // thread); commands and sampling go on, the status shows "debug halt".
  void hold(const std::function<bool()>& cond);
  bool start_halted() const { return opt_.debug_halt; }

 private:
  void start_of_simulation() override;
  void run();
  void sample();
  void commands();
  void exec(const std::string& line);
  void pace();
  std::string layout_json();
  void load_contract(const std::string& type, const std::string& unit_dir, YAML::Node& out, std::string& plugin);

  dt::sim::Board& board_;
  Options opt_;
  YAML::Node cfg_, board_doc_;
  Shm shm_;
  std::vector<Channel> ch_;
  std::map<std::string, std::map<std::string, std::function<void(const Args&)>>> actions_;
  struct Ring { std::string comp, name; uint32_t off = 0; std::string pending; };
  std::vector<Ring> rings_;
  struct CompInfo { std::string id, type, unit_dir, plugin, router; uint64_t base = 0; YAML::Node contract; };
  std::vector<CompInfo> comps_;
  std::map<std::string, std::unique_ptr<tlm_utils::simple_initiator_socket<Monitor>>> dbg_;
  std::map<std::string, std::pair<std::string, uint64_t>> windows_;
  uint32_t data_len_ = 0;

  double sample_hz_ = 30, speed_ = 1.0, tick_s_ = 1e-3;
  bool paused_ = false, ready_ = false, halted_ = false, stopping_ = false;
  using clock = std::chrono::steady_clock;
  clock::time_point wall0_, last_sample_, pace_wall0_, rate_wall_;
  double pace_sim0_ = 0, rate_sim_ = 0, rt_factor_ = 0;
  uint64_t samples_ = 0, sample_ns_ = 0;
};

}  // namespace dt::mon
