// Copyright 2022 ETH Zurich and University of Bologna.
// Solderpad Hardware License, Version 0.51, see LICENSE for details.
// SPDX-License-Identifier: SHL-0.51
//
// Author: Matteo Perotti <mperotti@iis.ee.ethz.ch>

#include "vector_macros.h"

#define VMV_X_S(RD, VS2) \
  asm volatile ("vmv.x.s %0, " #VS2 : "=r" (RD) :: "memory")

int8_t scalar_8b;
int16_t scalar_16b;
int32_t scalar_32b;
int64_t scalar_64b;

void TEST_CASE1() {
  scalar_8b = 0;
  VSET(16, e8, m1);
  VLOAD_8(v1, 55 << 0, 2, 3, 4, 5, 6, 7, 8, 1, 2, 3, 4, 5, 6, 7, 8);
  VMV_X_S(scalar_8b, v1);
  TEST_CHECK_SCALAR(1, scalar_8b, 55 << 0);

  scalar_16b = 0;
  VSET(16, e16, m1);
  VLOAD_16(v1, 55 << 8, 2, 3, 4, 5, 6, 7, 8, 1, 2, 3, 4, 5, 6, 7, 8);
  VMV_X_S(scalar_16b, v1);
  TEST_CHECK_SCALAR(2, scalar_16b, 55 << 8);

  scalar_32b = 0;
  VSET(16, e32, m1);
  VLOAD_32(v1, 55 << 16, 2, 3, 4, 5, 6, 7, 8, 1, 2, 3, 4, 5, 6, 7, 8);
  VMV_X_S(scalar_32b, v1);
  TEST_CHECK_SCALAR(3, scalar_32b, 55 << 16);

  scalar_64b = 0;
  VSET(16, e64, m1);
  VLOAD_64(v1, INT64_C(55) << 30, 2, 3, 4, 5, 6, 7, 8, 1, 2, 3, 4, 5, 6, 7, 8);
  VMV_X_S(scalar_64b, v1);
  TEST_CHECK_SCALAR(4, scalar_64b, INT64_C(55) << 30);
}

// Check special cases
void TEST_CASE2() {
  scalar_64b = 0;
  VSET(16, e64, m1);
  VLOAD_64(v1, INT64_C(55) << 30, 2, 3, 4, 5, 6, 7, 8, 1, 2, 3, 4, 5, 6, 7, 8);
  VSET(16, e64, m8);
  VMV_X_S(scalar_64b, v1);
  TEST_CHECK_SCALAR(5, scalar_64b, INT64_C(55) << 30);

  scalar_64b = 0;
  VSET(16, e64, m1);
  VLOAD_64(v1, INT64_C(55) << 30, 2, 3, 4, 5, 6, 7, 8, 1, 2, 3, 4, 5, 6, 7, 8);
  VSET_ZERO(e64, m1);
  VMV_X_S(scalar_64b, v1);
  TEST_CHECK_SCALAR(6, scalar_64b, INT64_C(55) << 30);

  scalar_64b = 0;
  VSET(16, e64, m1);
  VLOAD_64(v1, INT64_C(55) << 30, 2, 3, 4, 5, 6, 7, 8, 1, 2, 3, 4, 5, 6, 7, 8);
  VSET_ZERO(e64, m8);
  VMV_X_S(scalar_64b, v1);
  TEST_CHECK_SCALAR(7, scalar_64b, INT64_C(55) << 30);
}

// Test sign extension
void TEST_CASE3(void) {
  int64_t result;
  VSET(1, e8, m1);
  VLOAD_8(v1, 0x80);
  VMV_X_S(result, v1);
  TEST_CHECK_SCALAR(8, result, -INT64_C(128));

  VSET(1, e16, m1);
  VLOAD_16(v1, 0x8001);
  VMV_X_S(result, v1);
  TEST_CHECK_SCALAR(9, result, -INT64_C(32767));

  VSET(1, e32, m1);
  VLOAD_32(v1, 0x80000001);
  VMV_X_S(result, v1);
  TEST_CHECK_SCALAR(10, result, -INT64_C(2147483647));
}

int main(void) {
  INIT_CHECK();
  enable_vec();

  TEST_CASE1();
  TEST_CASE2();
  TEST_CASE3();

  EXIT_CHECK();
}
