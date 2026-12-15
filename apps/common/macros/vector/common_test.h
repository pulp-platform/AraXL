// Copyright 2026 ETH Zurich and University of Bologna.
// Solderpad Hardware License, Version 0.51, see LICENSE for details.
// SPDX-License-Identifier: SHL-0.51

#ifndef ARA_COMMON_TEST_H
#define ARA_COMMON_TEST_H

#include <stddef.h>
#include <stdint.h>

#define TEST_BUFFER                                                     \
  __attribute__((aligned(4 * NR_LANES * NR_CLUSTERS), section(".l2")))

// Shared fixtures use integer LMUL 1, 2, or 8 and preserve tails/masked elements.
// Return the actual VL; unsupported SEW/LMUL values leave vtype/VL unchanged.
static inline size_t test_set_vl(size_t avl, unsigned sew, unsigned lmul) {
  size_t vl;
#define TEST_SET_VL(W, M)                                                   \
  asm volatile("vsetvli %0, %1, e" #W ", m" #M ", tu, mu"                      \
               : "=r"(vl)                                                      \
               : "r"(avl)                                                      \
               : "memory")
#define TEST_SEW_CASE(W)                                                   \
  case W:                                                                      \
    switch (lmul) {                                                            \
    case 1: TEST_SET_VL(W, 1); break;                                       \
    case 2: TEST_SET_VL(W, 2); break;                                       \
    case 8: TEST_SET_VL(W, 8); break;                                       \
    default: return 0;                                                         \
    }                                                                         \
    break
  switch (sew) {
    TEST_SEW_CASE(8);
    TEST_SEW_CASE(16);
    TEST_SEW_CASE(32);
    TEST_SEW_CASE(64);
  default:
    return 0;
  }
#undef TEST_SEW_CASE
#undef TEST_SET_VL
  return vl;
}

#endif
