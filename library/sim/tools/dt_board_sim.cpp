// SPDX-License-Identifier: Apache-2.0
// dt_board_sim: runs a board file (boards/<name>.yaml) with the binary from its flash folder.
//
//   dt_board_sim <board.yaml> [options]
//     --flash DIR          flash folder (overrides flash.dir of the board file)
//     --library DIR        library root (default: the one this program was built from)
//     --time S             stop after S simulated seconds (default 60)
//     --uart-log FILE      also write what the serial endpoints receive to FILE
//     --stop-on TEXT       stop shortly after a received line starts with TEXT (default "END ")
//     --no-stop            ignore --stop-on
//     --press-on-prompt    "PROMPT press SW1 ..." -> click push_button 'sw1' after 0.3 s
//     --events FILE        write observability events (JSON lines) to FILE
//     --level LEVEL        default event level (error|warn|info|debug|trace), default warn
//     --level-of ID=LEVEL  event level of one component (repeatable)
//     --set ID.PARAM=VAL   override a component parameter (repeatable), e.g. --set icdi.mode=tcp
//     --list-ports         print every bindable port of every component and exit
//     --verbose            print the connection report
//     --monitor FILE       live monitoring with the board's monitor file (boards/<board>.monitor.yaml);
//                          "auto" = the board file's name with .monitor.yaml. See library/monitor/README.md
//     --shm NAME           shared memory name/path for the monitor (default: from the monitor file)
//     --speed X            pacing with --monitor: 1 = real time (default from the monitor file), 0 = max
//     --sample-hz N        monitor samples per wall-clock second (default from the monitor file)
//     --paused             start paused (resume from the monitor window)
//     --debug-halt         with --monitor: processors stop before their first instruction (debugger)
// Exit code: 0 when the last "END" line says PASS, 2 when it says FAIL/fatal, 3 when no END
// line was seen, 1 on a configuration error.
#include <systemc>

#include <chrono>
#include <cstdio>
#include <fstream>
#include <iostream>
#include <map>
#include <string>
#include <vector>

#include "dt/board_parts/push_button.hpp"
#include "dt/mon/monitor.hpp"
#include "dt/obs/hub.hpp"
#include "dt/serial/serial_endpoint.hpp"
#include "dt/sim/board.hpp"

#ifndef DT_LIBRARY_DIR
#define DT_LIBRARY_DIR "."
#endif

using namespace sc_core;

namespace dt::sim { void register_all_factories(); }

namespace {

dt::obs::Level parse_level(const std::string& s) {
  using L = dt::obs::Level;
  if (s == "off") return L::Off;
  if (s == "error") return L::Error;
  if (s == "warn") return L::Warn;
  if (s == "info") return L::Info;
  if (s == "debug") return L::Debug;
  if (s == "trace") return L::Trace;
  throw dt::sim::SimError("bad level '" + s + "'");
}

std::string json_escape(const std::string& s) {
  std::string r;
  for (char c : s) {
    if (c == '"' || c == '\\') { r += '\\'; r += c; }
    else if (static_cast<unsigned char>(c) < 0x20) { char b[8]; std::snprintf(b, sizeof b, "\\u%04x", c); r += b; }
    else r += c;
  }
  return r;
}

// Watches the serial endpoints' received text, line by line.
class Monitor : public sc_module {
 public:
  SC_HAS_PROCESS(Monitor);
  Monitor(sc_module_name n, dt::sim::Board& b, std::ostream* log, std::string stop_on, bool press)
      : sc_module(n), b_(b), log_(log), stop_on_(std::move(stop_on)), press_(press) {
    SC_THREAD(actions);
  }
  void on_byte(const std::string& src, uint8_t c, bool err) {
    if (err) { ++rx_errors_; return; }
    std::cout.put(static_cast<char>(c));
    if (c == '\n') std::cout.flush();
    if (log_) log_->put(static_cast<char>(c));
    std::string& line = line_[src];
    if (c == '\n' || c == '\r') {
      if (!line.empty()) on_line(line);
      line.clear();
    } else {
      line += static_cast<char>(c);
    }
  }
  std::string end_line, summary_line;
  unsigned rx_errors_ = 0;
  bool stopped_by_end = false;

 private:
  void on_line(const std::string& l) {
    if (l.rfind("SUMMARY", 0) == 0) summary_line = l;
    if (l.rfind("END", 0) == 0) end_line = l;
    if (!stop_on_.empty() && l.rfind(stop_on_, 0) == 0) {
      stopped_by_end = true;
      todo_.push_back({sc_time_stamp() + sc_time(20, SC_MS), "", true});
      ev_.notify(SC_ZERO_TIME);
    }
    if (press_ && l.rfind("PROMPT press ", 0) == 0) {
      std::string who = l.substr(13);
      who = who.substr(0, who.find(' '));
      for (auto& ch : who) ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
      todo_.push_back({sc_time_stamp() + sc_time(300, SC_MS), who, false});
      ev_.notify(SC_ZERO_TIME);
    }
  }
  struct Todo { sc_time at; std::string button; bool stop; };
  void actions() {
    for (;;) {
      wait(ev_);
      while (!todo_.empty()) {
        Todo t = todo_.front();
        todo_.erase(todo_.begin());
        if (t.at > sc_time_stamp()) wait(t.at - sc_time_stamp());
        if (t.stop) { sc_stop(); return; }
        dt::sim::Component* c = b_.component(t.button);
        if (c && c->type == "push_button") {
          static_cast<dt::board_parts::PushButton*>(c->handle)->click(0.2);
          std::cerr << "[dt_board_sim] " << sc_time_stamp().to_seconds() << " s: clicked " << t.button << "\n";
        } else {
          std::cerr << "[dt_board_sim] PROMPT asks for '" << t.button << "' but there is no push_button with that id\n";
        }
      }
    }
  }
  dt::sim::Board& b_;
  std::ostream* log_;
  std::string stop_on_;
  bool press_;
  std::map<std::string, std::string> line_;
  std::vector<Todo> todo_;
  sc_event ev_;
};

}  // namespace

int sc_main(int argc, char** argv) {
  dt::sim::register_all_factories();
  std::string board_file, uart_log, events_file, stop_on = "END ";
  dt::sim::Board::Options opt;
  opt.library_dir = DT_LIBRARY_DIR;
  double max_time = 60.0;
  bool list_ports = false, press = false;
  dt::mon::Options mopt;
  std::string monitor_file;
  dt::obs::Level level = dt::obs::Level::Warn;
  std::vector<std::pair<std::string, dt::obs::Level>> levels;
  for (int i = 1; i < argc; ++i) {
    std::string a = argv[i];
    auto next = [&]() -> std::string {
      if (i + 1 >= argc) { std::cerr << a << " needs a value\n"; std::exit(1); }
      return argv[++i];
    };
    try {
      if (a == "--flash") opt.flash_dir = next();
      else if (a == "--library") opt.library_dir = next();
      else if (a == "--time") max_time = std::stod(next());
      else if (a == "--uart-log") uart_log = next();
      else if (a == "--stop-on") stop_on = next();
      else if (a == "--no-stop") stop_on.clear();
      else if (a == "--press-on-prompt") press = true;
      else if (a == "--events") events_file = next();
      else if (a == "--level") level = parse_level(next());
      else if (a == "--level-of") {
        std::string v = next();
        auto eq = v.find('=');
        if (eq == std::string::npos) throw dt::sim::SimError("--level-of ID=LEVEL");
        levels.push_back({v.substr(0, eq), parse_level(v.substr(eq + 1))});
      }
      else if (a == "--set") {
        std::string v = next();
        auto eq = v.find('=');
        if (eq == std::string::npos || v.find('.') > eq) throw dt::sim::SimError("--set ID.PARAM=VALUE");
        opt.overrides[v.substr(0, eq)] = v.substr(eq + 1);
      }
      else if (a == "--list-ports") list_ports = true;
      else if (a == "--monitor") monitor_file = next();
      else if (a == "--shm") mopt.shm_name = next();
      else if (a == "--speed") mopt.speed = std::stod(next());
      else if (a == "--sample-hz") mopt.sample_hz = std::stod(next());
      else if (a == "--paused") mopt.start_paused = true;
      else if (a == "--debug-halt") mopt.debug_halt = true;
      else if (a == "--verbose") opt.verbose = true;
      else if (a == "-h" || a == "--help") {
        std::cout << "usage: dt_board_sim <board.yaml> [--flash DIR] [--time S] [--uart-log FILE] "
                     "[--press-on-prompt] [--events FILE] [--level L] [--level-of ID=L] [--list-ports] [--verbose]\n"
                     "       [--monitor FILE|auto] [--shm NAME] [--speed X] [--sample-hz N] [--paused] [--debug-halt]\n";
        return 0;
      }
      else if (!a.empty() && a[0] == '-') throw dt::sim::SimError("unknown option " + a);
      else board_file = a;
    } catch (const std::exception& e) {
      std::cerr << "dt_board_sim: " << e.what() << "\n";
      return 1;
    }
  }
  if (board_file.empty()) { std::cerr << "dt_board_sim: board file missing (--help)\n"; return 1; }

  std::ofstream events;
  auto& hub = dt::obs::Hub::instance();
  hub.set_default_level(level);
  for (auto& [id, l] : levels) hub.set_level(id, l);
  if (!events_file.empty()) {
    events.open(events_file);
    hub.add_sink([&events](const dt::obs::Event& e) {
      events << "{\"t\":" << e.time_s << ",\"src\":\"" << json_escape(e.source) << "\",\"type\":\""
             << json_escape(e.type) << "\"";
      for (auto& [k, v] : e.data) events << ",\"" << json_escape(k) << "\":\"" << json_escape(v) << "\"";
      events << "}\n";
    });
  }
  // Warnings and errors always reach stderr.
  hub.add_sink([](const dt::obs::Event& e) {
    auto it = e.data.find("level");
    if (it == e.data.end() || (it->second != "warn" && it->second != "error")) return;
    std::cerr << "[" << e.time_s << " s] " << it->second << " " << e.source << " " << e.type;
    for (auto& [k, v] : e.data) if (k != "level") std::cerr << " " << k << "=" << v;
    std::cerr << "\n";
  });

  dt::sim::Board board(opt);
  std::ofstream ulog;
  if (!uart_log.empty()) ulog.open(uart_log);
  Monitor* mon = nullptr;
  dt::mon::Monitor* live = nullptr;
  try {
    board.load(board_file);
    if (list_ports) { board.dump_ports(std::cout); return 0; }
    if (opt.verbose) for (auto& l : board.connection_report()) std::cerr << "[connect] " << l << "\n";
    mon = new Monitor("dt_monitor", board, ulog.is_open() ? &ulog : nullptr, stop_on, press);
    for (auto& c : board.components())
      if (c->type == "icdi_vcp") {
        auto* ep = static_cast<dt::serial::SerialEndpoint*>(c->handle);
        const std::string id = c->id;
        ep->on_byte = [mon, id](uint8_t ch, bool err) { mon->on_byte(id, ch, err); };
      }
    if (!monitor_file.empty()) {
      if (monitor_file == "auto") {
        monitor_file = board_file;
        const auto dot = monitor_file.rfind(".yaml");
        if (dot != std::string::npos) monitor_file.erase(dot);
        monitor_file += ".monitor.yaml";
      }
      mopt.board_yaml = board_file;
      mopt.monitor_yaml = monitor_file;
      mopt.library_dir = opt.library_dir;
      live = new dt::mon::Monitor("dt_live_monitor", board, mopt);
      live->setup();
    }
  } catch (const std::exception& e) {
    std::cerr << "dt_board_sim: " << board_file << ": " << e.what() << "\n";
    return 1;
  }
  std::cerr << "[dt_board_sim] board '" << board.name() << "', flash folder '" << board.flash_dir() << "'\n";
  const auto wall0 = std::chrono::steady_clock::now();
  try {
    sc_start(sc_time(max_time, SC_SEC));
  } catch (const std::exception& e) {
    std::cerr << "dt_board_sim: simulation error: " << e.what() << "\n";
    return 1;
  }
  const double wall = std::chrono::duration<double>(std::chrono::steady_clock::now() - wall0).count();
  std::cout.flush();
  if (live) {
    live->finish();
    std::cerr << "\n[monitor] " << live->samples() << " samples, " << live->sampling_wall_s() * 1e3
              << " ms wall clock spent sampling (" << (wall > 0 ? 100.0 * live->sampling_wall_s() / wall : 0)
              << " % of the run)";
  }
  std::cerr << "\n[dt_board_sim] simulated " << sc_time_stamp().to_seconds() << " s in " << wall
            << " s wall clock" << (mon->stopped_by_end ? " (stopped after END)" : "") << "\n";
  if (mon->rx_errors_) std::cerr << "[dt_board_sim] serial receive errors: " << mon->rx_errors_ << "\n";
  if (!mon->summary_line.empty()) std::cerr << "[dt_board_sim] " << mon->summary_line << "\n";
  if (mon->end_line.empty()) { std::cerr << "[dt_board_sim] no END line\n"; return 3; }
  std::cerr << "[dt_board_sim] " << mon->end_line << "\n";
  return mon->end_line.find("PASS") != std::string::npos ? 0 : 2;
}
