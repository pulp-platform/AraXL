// Copyright 2026 ETH Zurich and University of Bologna.
// Solderpad Hardware License, Version 0.51, see LICENSE for details.
// SPDX-License-Identifier: SHL-0.51

#ifndef ARA_COMMON_TEST_H
#define ARA_COMMON_TEST_H

#include <stddef.h>
#include <stdint.h>
#include "vector_macros.h"

#define TEST_BUFFER                                                     \
  __attribute__((aligned(4 * NR_LANES * NR_CLUSTERS), section(".l2")))

// Select a vector configuration when the test supplies SEW or LMUL at runtime.
// Return the actual VL; unsupported SEW/LMUL values leave vtype/VL unchanged.
static inline size_t test_set_vl(size_t avl, unsigned sew, unsigned lmul) {
  // Keep zero AVL in a writable register to request VL=0 instead of VLMAX.
  asm volatile ("" : "+r" (avl));
#define TEST_SEW_CASE(W) \
  case W: \
    switch (lmul) { \
    case 1: return VSET(avl, e##W, m1, tu, mu); \
    case 2: return VSET(avl, e##W, m2, tu, mu); \
    case 8: return VSET(avl, e##W, m8, tu, mu); \
    default: return 0; \
    }
  switch (sew) {
    TEST_SEW_CASE(8);
    TEST_SEW_CASE(16);
    TEST_SEW_CASE(32);
    TEST_SEW_CASE(64);
  default:
    return 0;
  }
#undef TEST_SEW_CASE
}

#endif
