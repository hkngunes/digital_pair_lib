// Tiny dependency-free test helper.
#pragma once
#include <cstdio>
#include <functional>
#include <string>
#include <vector>

namespace mt {
inline int& failures() { static int f = 0; return f; }
inline std::vector<std::pair<std::string, std::function<void()>>>& registry() {
  static std::vector<std::pair<std::string, std::function<void()>>> r;
  return r;
}
struct Reg { Reg(const char* n, std::function<void()> f) { registry().emplace_back(n, std::move(f)); } };
inline int run_all() {
  for (auto& [name, fn] : registry()) {
    const int before = failures();
    fn();
    std::printf("[%s] %s\n", failures() == before ? "PASS" : "FAIL", name.c_str());
  }
  std::printf("%zu tests, %d failed checks\n", registry().size(), failures());
  return failures() ? 1 : 0;
}
// For tests that run checks inline (e.g. inside a SystemC thread).
inline int run_all_already_run() {
  std::printf("%s: %d failed checks\n", failures() ? "FAIL" : "PASS", failures());
  return failures() ? 1 : 0;
}
}  // namespace mt

#define MT_CAT2(a, b) a##b
#define MT_CAT(a, b) MT_CAT2(a, b)
#define TEST(name) static void name(); static mt::Reg MT_CAT(reg_, name)(#name, name); static void name()
#define CHECK_EQ(a, b) do { auto _a = (a); auto _b = (b); if (!(_a == _b)) { ++mt::failures(); \
  std::printf("  %s:%d CHECK_EQ(%s, %s) failed: 0x%llX != 0x%llX\n", __FILE__, __LINE__, #a, #b, \
  (unsigned long long)_a, (unsigned long long)_b); } } while (0)
#define CHECK(c) do { if (!(c)) { ++mt::failures(); std::printf("  %s:%d CHECK(%s) failed\n", __FILE__, __LINE__, #c); } } while (0)
#define CHECK_NEAR(a, b, tol) do { double _a = (a), _b = (b); if (!(_a - _b <= (tol) && _b - _a <= (tol))) { ++mt::failures(); \
  std::printf("  %s:%d CHECK_NEAR(%s, %s) failed: %g vs %g\n", __FILE__, __LINE__, #a, #b, _a, _b); } } while (0)
#define CHECK_STR(a, b) do { std::string _a = (a), _b = (b); if (_a != _b) { ++mt::failures(); \
  std::printf("  %s:%d CHECK_STR(%s, %s) failed: \"%s\" != \"%s\"\n", __FILE__, __LINE__, #a, #b, _a.c_str(), _b.c_str()); } } while (0)
