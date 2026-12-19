// SPDX-License-Identifier: Apache-2.0
// Shared-memory segment between the simulator (writer) and the monitor process (reader).
//
// One file-backed memory map (Linux: /dev/shm/<name>, else the temp folder; Windows: %TEMP%).
// The file is the whole contract; library/monitor/README.md "Paylaşımlı bellek düzeni" has the
// byte layout and library/monitor/gui/dt_monitor.py reads it with Python's mmap.
//
//   [0, 4096)            header (Header, little-endian)
//   [layout_off, +len)   JSON text: board, channels, rings, view configuration (written once)
//   [data_off, +len)     sample values (seqlock: header.seq odd while writing)
//   [valid_off, +n)      one byte per channel: 1 = last read succeeded
//   [cmd_off, ...)       command slots written by the monitor process (text, NUL terminated)
//   [ring_off, ...)      byte rings (serial consoles, event lines): u64 write position + data
#pragma once

#include <cstddef>
#include <cstdint>
#include <string>

namespace dt::mon {

constexpr uint32_t kMagic = 0x4E4D5444;  // "DTMN"
constexpr uint32_t kVersion = 1;
constexpr uint32_t kHeaderSize = 4096;

#pragma pack(push, 1)
struct Header {
  uint32_t magic, version, header_size, total_size;   // 0
  uint32_t layout_off, layout_len, data_off, data_len; // 16
  uint32_t seq;                                        // 32: seqlock, odd = sample being written
  uint32_t status;                                     // 36: bit0 running, bit1 paused, bit2 finished, bit3 debug halt
  double sim_time_s;                                   // 40
  double wall_time_s;                                  // 48: since simulation start
  double rt_factor;                                    // 56: simulated s per wall s (recent)
  uint64_t sample_count;                               // 64
  uint32_t sim_pid;                                    // 72
  uint32_t valid_off;                                  // 76
  uint32_t cmd_off, cmd_slots, cmd_slot_size;          // 80
  uint32_t cmd_head;                                   // 92: written by the monitor process
  uint32_t cmd_tail;                                   // 96: written by the simulator
  uint32_t ring_off, ring_count, ring_size;            // 100: each ring = u64 wpos + ring_size bytes
  double speed;                                        // 112: pacing target (0 = as fast as possible)
  uint64_t monitor_ns;                                 // 120: total wall ns spent in sampling
  uint32_t layout_seq;                                 // 128: reserved (layout is written once)
  uint32_t monitor_heartbeat;                          // 132: written by the monitor process
};
#pragma pack(pop)
static_assert(sizeof(Header) == 136, "header layout");

enum Status : uint32_t { kRunning = 1, kPaused = 2, kFinished = 4, kHalted = 8 };

class Shm {
 public:
  Shm() = default;
  ~Shm();
  Shm(const Shm&) = delete;
  Shm& operator=(const Shm&) = delete;

  // Creates (or truncates) the segment. name: plain file name or a path.
  void create(const std::string& name, size_t size);
  void close();
  uint8_t* base() const { return base_; }
  size_t size() const { return size_; }
  const std::string& path() const { return path_; }
  Header& hdr() const { return *reinterpret_cast<Header*>(base_); }

  static std::string default_path(const std::string& name);

 private:
  uint8_t* base_ = nullptr;
  size_t size_ = 0;
  std::string path_;
#ifdef _WIN32
  void* file_ = nullptr;
  void* map_ = nullptr;
#else
  int fd_ = -1;
#endif
};

// Store with release ordering / load with acquire ordering on mapped memory.
inline void store_release(uint32_t* p, uint32_t v) { __atomic_store_n(p, v, __ATOMIC_RELEASE); }
inline void store_release(uint64_t* p, uint64_t v) { __atomic_store_n(p, v, __ATOMIC_RELEASE); }
inline uint32_t load_acquire(const uint32_t* p) { return __atomic_load_n(p, __ATOMIC_ACQUIRE); }

}  // namespace dt::mon
