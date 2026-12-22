// Copyright 2021 ETH Zurich and University of Bologna.
// Solderpad Hardware License, Version 0.51, see LICENSE for details.
// SPDX-License-Identifier: SHL-0.51
//
// Author: Matheus Cavalcante <matheusd@iis.ee.ethz.ch>
//         Basile Bougenot <bbougenot@student.ethz.ch>

#include "mask_test.h"
#include "vector_macros.h"

// masked
void TEST_CASE1(void) {
  VSET(4, e32, m1);
  VCLEAR(v2);
  VLOAD_32(v2, 7, 0, 0, 0);
  VLOAD_32(v0, 5, 0, 0, 0);
  // Declare the scalar result as an output of the instruction.
  uint64_t scalar;
  asm volatile("vcpop.m %0, v2, v0.t" : "=r"(scalar)::"memory");
  XCMP(1, scalar, 2);

  VSET(32, e32, m1);
  // Use explicit 32-bit values for these 32-bit loads.
  VLOAD_32(v8, 0xffffffff, 0x88, 0x1, 0x1F, 0xffffffff, 0x88, 0x1, 0x1F,
           0xffffffff, 0x88, 0x1, 0x1F, 0xffffffff, 0x88, 0x1, 0x1F, 0, 0, 0, 0,
           0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0);
  VLOAD_32(v0, 0xffffffff, 0xfffffff7, 0xffffffff, 0xffffffff, 0xffffffff,
           0xffffffff, 0xffffffff, 0xffffffff, 0xffffffff, 0xffffffff,
           0xffffffff, 0xffffffff, 0xffffffff, 0xffffffff, 0xffffffff,
           0xffffffff, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0);
  VSET(1024, e8, m8);
  asm volatile("vcpop.m %0, v8, v0.t" : "=r"(scalar)::"memory");
  XCMP(2, scalar, 159);
}

// unmasked
void TEST_CASE2(void) {
  VSET(4, e32, m1);
  VLOAD_32(v2, 0xffffffff, 0x88, 0x1, 0x1F);
  // Read the full-width scalar result directly from the output register.
  uint64_t scalar;
  VSET(128, e32, m2);
  asm volatile("vcpop.m %0, v2" : "=r"(scalar)::"memory");
  XCMP(3, scalar, 40);

  VSET(8, e32, m1);
  VLOAD_32(v0, 0xffffffff, 0x88, 0x1, 0x1F, 0xffffffff, 0x88, 0x1, 0x1F);
  VSET(256, e8, m8);
  asm volatile("vcpop.m %0, v0" : "=r"(scalar)::"memory");
  XCMP(4, scalar, 80);

  VSET(16, e32, m1);
  VLOAD_32(v0, 0xffffffff, 0x88, 0x1, 0x1F, 0xffffffff, 0x88, 0x1, 0x1F,
           0xffffffff, 0x88, 0x1, 0x1F, 0xffffffff, 0x88, 0x1, 0x1F);
  VSET(1024, e8, m8);
  asm volatile("vcpop.m %0, v0" : "=r"(scalar)::"memory");
  XCMP(5, scalar, 160);

  VSET(8, e32, m1);
  VLOAD_32(v2, 0xffffffff, 0x88, 0x1, 0x1F, 0xffffffff, 0x88, 0x1, 0x1F);
  VSET(256, e8, m1);
  asm volatile("vcpop.m %0, v2" : "=r"(scalar)::"memory");
  XCMP(6, scalar, 80);

  VSET(2, e32, m1);
  VLOAD_8(v2, 0xFF, 0x88);
  VSET(16, e16, m1);
  asm volatile("vcpop.m %0, v2" : "=r"(scalar)::"memory");
  XCMP(7, scalar, 10);

  VSET(4, e32, m1);
  VLOAD_32(v2, 0xF, 0, 0, 0);
  asm volatile("vcpop.m %0, v2" : "=r"(scalar)::"memory");
  XCMP(8, scalar, 4);
}

// Instruction-specific scalar oracle; the shared header owns only setup.
static uint32_t pop_prefix[2][MASK_TEST_WINDOW_BITS / 8 + 1];

static unsigned pop8(unsigned x) {
  x -= (x >> 1) & 0x55;
  x = (x & 0x33) + ((x >> 2) & 0x33);
  return (x + (x >> 4)) & 0x0f;
}

static void vcpop_prepare(unsigned pattern) {
  (void)pattern;
  pop_prefix[0][0] = pop_prefix[1][0] = 0;
  for (size_t b = 0; b < MASK_TEST_WINDOW_BITS / 8; ++b) {
    pop_prefix[0][b + 1] = pop_prefix[0][b] + pop8(mask_test_source[b]);
    pop_prefix[1][b + 1] =
        pop_prefix[1][b] + pop8(mask_test_source[b] & mask_test_predicate[b]);
  }
}

static unsigned vcpop_expected(size_t vl, unsigned masked) {
  const size_t byte = vl / 8;
  const unsigned tail = vl % 8;
  unsigned count = pop_prefix[masked][byte];
  if (tail) {
    unsigned x = mask_test_source[byte] & ((1u << tail) - 1);
    if (masked)
      x &= mask_test_predicate[byte];
    count += pop8(x);
  }
  return count;
}

static void vcpop_check_case(const mask_test_case_t *test) {
  uint64_t plain = 1337, masked = 1337;
  // Consecutive instructions must overwrite rd even when the actual VL is zero.
  asm volatile("vcpop.m %0, v8\n\tvcpop.m %1, v8, v0.t"
               : "+&r"(plain), "+r"(masked)::"memory");
  const unsigned expected_plain =
      test->pattern == MaskTestPair
          ? (unsigned)(test->pair_bit < test->vl) +
                (unsigned)(test->pair_bit + 1 < test->vl)
          : vcpop_expected(test->vl, 0);
  const unsigned expected_masked =
      test->pattern == MaskTestPair ? (unsigned)(test->pair_bit + 1 < test->vl)
                                    : vcpop_expected(test->vl, 1);
  mask_test_check(test, "unmasked", plain, expected_plain);
  mask_test_check(test, "masked", masked, expected_masked);
}

static void vcpop_discard_result(void) {
  asm volatile("vcpop.m zero, v8\n\tvcpop.m zero, v0" ::: "memory");
}

static void vcpop_maximum_and_aliases(void) {
  mask_test_fill(0xff, 0xff);
  mask_test_load_masks(MASK_TEST_BITS);
  const size_t vl = mask_test_set_vl((size_t)-1, 8, 8);
  const mask_test_case_t test = {MaskTestMaximum, 8, 8, MASK_TEST_BITS, vl, 0};
  uint64_t plain, masked, alias;
  asm volatile("vcpop.m %0, v8\n\tvcpop.m %1, v8, v0.t\n\t"
               "vcpop.m %2, v0, v0.t\n\tvcpop.m zero, v8"
               : "=&r"(plain), "=&r"(masked), "=r"(alias)::"memory");
  mask_test_check(&test, "VLMAX", vl, MASK_TEST_BITS);
  mask_test_check(&test, "maximum unmasked", plain, vl);
  mask_test_check(&test, "maximum masked", masked, vl);
  mask_test_check(&test, "vs2=v0 masked", alias, vl);
  // Mask registers remain legal at unaligned register numbers under m8.
  asm volatile("vlm.v v31, (%1)\n\tvcpop.m %0, v31"
               : "=r"(plain)
               : "r"(mask_test_source)
               : "v31", "memory");
  mask_test_check(&test, "vs2=v31", plain, vl);
  for (size_t b = 0; b < MASK_TEST_BYTES; ++b)
    mask_test_predicate[b] = 0;
  asm volatile("vlm.v v0, (%1)\n\tvcpop.m %0, v8, v0.t"
               : "=r"(masked)
               : "r"(mask_test_predicate)
               : "v0", "memory");
  mask_test_check(&test, "maximum empty predicate", masked, 0);
  mask_test_fill(0, 0);
  mask_test_source[MASK_TEST_BYTES - 1] = 0x80;
  mask_test_predicate[MASK_TEST_BYTES - 1] = 0x80;
  mask_test_load_masks(MASK_TEST_BITS);
  asm volatile("vcpop.m %0, v8\n\tvcpop.m %1, v8, v0.t"
               : "=&r"(plain), "=r"(masked)::"memory");
  mask_test_check(&test, "highest bit unmasked", plain, 1);
  mask_test_check(&test, "highest bit masked", masked, 1);
}

void TEST_CASE3(void) {
  mask_test_begin("VCPOP");
  mask_test_boundaries(vcpop_prepare, vcpop_check_case);
  vcpop_maximum_and_aliases();
  mask_test_pairs(vcpop_check_case);
  mask_test_layout(vcpop_prepare, vcpop_check_case, vcpop_discard_result);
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
