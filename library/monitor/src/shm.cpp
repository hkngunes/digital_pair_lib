// SPDX-License-Identifier: Apache-2.0
#include "dt/mon/shm.hpp"

#include <cstdlib>
#include <cstring>
#include <stdexcept>

#ifdef _WIN32
#include <windows.h>
#else
#include <fcntl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>
#endif

namespace dt::mon {

std::string Shm::default_path(const std::string& name) {
  if (name.find('/') != std::string::npos || name.find('\\') != std::string::npos) return name;
#ifdef _WIN32
  char buf[MAX_PATH];
  DWORD n = GetTempPathA(MAX_PATH, buf);
  return std::string(buf, n) + name;
#else
  struct stat st;
  if (stat("/dev/shm", &st) == 0 && S_ISDIR(st.st_mode)) return "/dev/shm/" + name;
  const char* t = std::getenv("TMPDIR");
  return std::string(t ? t : "/tmp") + "/" + name;
#endif
}

Shm::~Shm() { close(); }

void Shm::create(const std::string& name, size_t size) {
  close();
  path_ = default_path(name);
  size_ = size;
#ifdef _WIN32
  HANDLE f = CreateFileA(path_.c_str(), GENERIC_READ | GENERIC_WRITE, FILE_SHARE_READ | FILE_SHARE_WRITE | FILE_SHARE_DELETE,
                         nullptr, CREATE_ALWAYS, FILE_ATTRIBUTE_TEMPORARY, nullptr);
  if (f == INVALID_HANDLE_VALUE) throw std::runtime_error("monitor: cannot create " + path_);
  HANDLE m = CreateFileMappingA(f, nullptr, PAGE_READWRITE, static_cast<DWORD>(static_cast<uint64_t>(size) >> 32),
                                static_cast<DWORD>(size), nullptr);
  if (!m) { CloseHandle(f); throw std::runtime_error("monitor: CreateFileMapping failed for " + path_); }
  void* p = MapViewOfFile(m, FILE_MAP_ALL_ACCESS, 0, 0, size);
  if (!p) { CloseHandle(m); CloseHandle(f); throw std::runtime_error("monitor: MapViewOfFile failed"); }
  file_ = f; map_ = m; base_ = static_cast<uint8_t*>(p);
#else
  fd_ = ::open(path_.c_str(), O_RDWR | O_CREAT | O_TRUNC, 0644);
  if (fd_ < 0) throw std::runtime_error("monitor: cannot create " + path_);
  if (ftruncate(fd_, static_cast<off_t>(size)) != 0) throw std::runtime_error("monitor: ftruncate failed for " + path_);
  void* p = mmap(nullptr, size, PROT_READ | PROT_WRITE, MAP_SHARED, fd_, 0);
  if (p == MAP_FAILED) throw std::runtime_error("monitor: mmap failed for " + path_);
  base_ = static_cast<uint8_t*>(p);
#endif
  std::memset(base_, 0, size);
}

void Shm::close() {
  if (!base_) return;
#ifdef _WIN32
  UnmapViewOfFile(base_);
  CloseHandle(static_cast<HANDLE>(map_));
  CloseHandle(static_cast<HANDLE>(file_));
#else
  munmap(base_, size_);
  ::close(fd_);
  fd_ = -1;
#endif
  base_ = nullptr;
}

}  // namespace dt::mon
