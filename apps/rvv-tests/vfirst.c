// Copyright 2021 ETH Zurich and University of Bologna.
// Solderpad Hardware License, Version 0.51, see LICENSE for details.
// SPDX-License-Identifier: SHL-0.51
//
// Author: Matheus Cavalcante <matheusd@iis.ee.ethz.ch>
//         Basile Bougenot <bbougenot@student.ethz.ch>

#include "mask_test.h"
#include "vector_macros.h"

void TEST_CASE1() {
  VSET(4, e32, m1);
  VLOAD_32(v2, 3);
  VLOAD_32(v0, 2, 0, 0, 0);
  uint64_t scalar;
  asm volatile("vfirst.m %0, v2, v0.t" : "=r"(scalar)::"memory");
  XCMP(1, scalar, 1);
}

void TEST_CASE2() {
  VSET(4, e32, m1);
  VLOAD_32(v2, 1, 2, 3, 4);
  VLOAD_32(v0, 0, 0, 0, 0);
  uint64_t scalar;
  asm volatile("vfirst.m %0, v2, v0.t" : "=r"(scalar)::"memory");
  XCMP(2, scalar, UINT64_MAX);
}

// Instruction-specific first-bit oracle, independent of the vector result.
static size_t first_bit[2];

static void vfirst_prepare(unsigned pattern) {
  (void)pattern;
  first_bit[0] = first_bit[1] = (size_t)-1;
  for (size_t bit = 0; bit < MASK_TEST_WINDOW_BITS; ++bit) {
    const unsigned source = (mask_test_source[bit / 8] >> (bit % 8)) & 1;
    const unsigned predicate = (mask_test_predicate[bit / 8] >> (bit % 8)) & 1;
    if (source && first_bit[0] == (size_t)-1)
      first_bit[0] = bit;
    if (source && predicate && first_bit[1] == (size_t)-1)
      first_bit[1] = bit;
    if (first_bit[0] != (size_t)-1 && first_bit[1] != (size_t)-1)
      break;
  }
}

static void vfirst_check_case(const mask_test_case_t *test) {
  uint64_t plain = 1337, masked = 1337;
  asm volatile("vfirst.m %0, v8\n\tvfirst.m %1, v8, v0.t"
               : "+&r"(plain), "+r"(masked)::"memory");
  const size_t expected_plain =
      test->pattern == MaskTestPair ? test->pair_bit : first_bit[0];
  const size_t expected_masked =
      test->pattern == MaskTestPair ? test->pair_bit + 1 : first_bit[1];
  mask_test_check(test, "unmasked", plain,
                  expected_plain < test->vl ? expected_plain : UINT64_MAX);
  mask_test_check(test, "masked", masked,
                  expected_masked < test->vl ? expected_masked : UINT64_MAX);
}

static void vfirst_discard_result(void) {
  asm volatile("vfirst.m zero, v8\n\tvfirst.m zero, v0" ::: "memory");
}

static void vfirst_maximum_and_aliases(void) {
  mask_test_fill(0xff, 0xff);
  mask_test_load_masks(MASK_TEST_BITS);
  const size_t vl = mask_test_set_vl((size_t)-1, 8, 8);
  const mask_test_case_t test = {MaskTestMaximum, 8, 8, MASK_TEST_BITS, vl, 0};
  uint64_t plain, masked, alias;
  asm volatile("vfirst.m %0, v8\n\tvfirst.m %1, v8, v0.t\n\t"
               "vfirst.m %2, v0, v0.t\n\tvfirst.m zero, v8"
               : "=&r"(plain), "=&r"(masked), "=r"(alias)::"memory");
  mask_test_check(&test, "VLMAX", vl, MASK_TEST_BITS);
  mask_test_check(&test, "maximum unmasked", plain, 0);
  mask_test_check(&test, "maximum masked", masked, 0);
  mask_test_check(&test, "vs2=v0 masked", alias, 0);
  asm volatile("vlm.v v31, (%1)\n\tvfirst.m %0, v31"
               : "=r"(plain)
               : "r"(mask_test_source)
               : "v31", "memory");
  mask_test_check(&test, "vs2=v31", plain, 0);
  for (size_t b = 0; b < MASK_TEST_BYTES; ++b)
    mask_test_predicate[b] = 0;
  asm volatile("vlm.v v0, (%1)\n\tvfirst.m %0, v8, v0.t"
               : "=r"(masked)
               : "r"(mask_test_predicate)
               : "v0", "memory");
  mask_test_check(&test, "maximum empty predicate", masked, UINT64_MAX);
  mask_test_fill(0, 0);
  mask_test_source[MASK_TEST_BYTES - 1] = 0x80;
  mask_test_predicate[MASK_TEST_BYTES - 1] = 0x80;
  mask_test_load_masks(MASK_TEST_BITS);
  asm volatile("vfirst.m %0, v8\n\tvfirst.m %1, v8, v0.t"
               : "=&r"(plain), "=r"(masked)::"memory");
  mask_test_check(&test, "highest index unmasked", plain, MASK_TEST_BITS - 1);
  mask_test_check(&test, "highest index masked", masked, MASK_TEST_BITS - 1);
}

void TEST_CASE3(void) {
  mask_test_begin("VFIRST");
  mask_test_boundaries(vfirst_prepare, vfirst_check_case);
  vfirst_maximum_and_aliases();
  mask_test_pairs(vfirst_check_case);
  mask_test_layout(vfirst_prepare, vfirst_check_case, vfirst_discard_result);
  num_failed += mask_test_finish(MASK_TEST_SCALAR_SWEEP_CHECKS + 8 +
                                 MASK_TEST_SCALAR_LAYOUT_CHECKS);
}

int main(void) {
  INIT_CHECK();
  enable_vec();
  enable_fp();
  TEST_CASE1();
  TEST_CASE2();
  TEST_CASE3();
  EXIT_CHECK();
}
