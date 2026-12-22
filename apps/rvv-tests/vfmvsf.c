// Copyright 2022 ETH Zurich and University of Bologna.
// Solderpad Hardware License, Version 0.51, see LICENSE for details.
// SPDX-License-Identifier: SHL-0.51
//
// Author: Matteo Perotti <mperotti@iis.ee.ethz.ch>

#include "vector_macros.h"

#define VFMV_S_F(VD, DATA) \
  asm volatile ("fmv.d.x ft0, %0\n\tvfmv.s.f " #VD ", ft0" \
                :: "r" (DATA) : "ft0", #VD, "memory")

void TEST_CASE1() {
  VSET(16, e16, m1);
  VLOAD_16(v1, 1, 2, 3, 4, 5, 6, 7, 8, 1, 2, 3, 4, 5, 6, 7, 8);
  VFMV_S_F(v1, UINT64_C(0xffffffffffffbb1e));
  VCMP_U16(1, v1, 0xbb1e);

  VSET(16, e32, m1);
  VLOAD_32(v1, 1, 2, 3, 4, 5, 6, 7, 8, 1, 2, 3, 4, 5, 6, 7, 8);
  VFMV_S_F(v1, UINT64_C(0xffffffffbe9451b0));
  VCMP_U32(2, v1, 0xbe9451b0);

  VSET(16, e64, m1, tu, mu);
  VLOAD_64(v1, 1, 2, 3, 4, 5, 6, 7, 8, 1, 2, 3, 4, 5, 6, 7, 8);
  VFMV_S_F(v1, UINT64_C(0xbfe8d9d3f67536d2));
  VCMP_U64(3, v1, UINT64_C(0xbfe8d9d3f67536d2), 2, 3, 4, 5, 6, 7, 8,
           1, 2, 3, 4, 5, 6, 7, 8);
}

// Check special cases
void TEST_CASE2() {
  VSET(16, e64, m1);
  VLOAD_64(v1, 1, 2, 3, 4, 5, 6, 7, 8, 1, 2, 3, 4, 5, 6, 7, 8);
  VSET(16, e64, m8);
  VFMV_S_F(v1, UINT64_C(0xbfe8d9d3f67536d2));
  VSET(1, e64, m1);
  VCMP_U64(4, v1, UINT64_C(0xbfe8d9d3f67536d2));

  VSET(16, e64, m1);
  VLOAD_64(v1, 1, 2, 3, 4, 5, 6, 7, 8, 1, 2, 3, 4, 5, 6, 7, 8);
  VSET_ZERO(e64, m1);
  VFMV_S_F(v1, UINT64_C(0xbfe8d9d3f67536d2));
  VSET(1, e64, m1);
  VCMP_U64(5, v1, 1);

  VSET(16, e64, m1);
  VLOAD_64(v1, 1, 2, 3, 4, 5, 6, 7, 8, 1, 2, 3, 4, 5, 6, 7, 8);
  VSET_ZERO(e64, m8);
  VFMV_S_F(v1, UINT64_C(0xbfe8d9d3f67536d2));
  VSET(1, e64, m1);
  VCMP_U64(6, v1, 1);
}

int main(void) {
  INIT_CHECK();
  enable_vec();
  enable_fp();

  TEST_CASE1();
  TEST_CASE2();

  EXIT_CHECK();
}
