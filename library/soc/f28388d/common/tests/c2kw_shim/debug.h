// SPDX-License-Identifier: Apache-2.0
// Host replacement of C2000Ware debug.h: ASSERT checks are counted, not fatal.
#ifndef DEBUG_H
#define DEBUG_H
#include <cstdio>
namespace dtshim { inline int& assert_failures() { static int n = 0; return n; } }
#define ASSERT(expr) do { if (!(expr)) { ++dtshim::assert_failures(); \
  std::printf("  driverlib ASSERT failed: %s (%s:%d)\n", #expr, __FILE__, __LINE__); } } while (0)
#endif
