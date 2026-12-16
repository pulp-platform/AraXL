// Copyright 2021 ETH Zurich and University of Bologna.
// Solderpad Hardware License, Version 0.51, see LICENSE for details.
// SPDX-License-Identifier: SHL-0.51
//
// Author: Matteo Perotti
//
// The fixtures use whole-register loads and stores.

#include "vector_macros.h"
#include "common_test.h"

// The destination group is managed by the test, as with VLOAD.
#define VMV_NR_V(NREG, VD, VS2) \
  asm volatile ("vmv" #NREG "r.v " #VD ", " #VS2 ::: "memory")

enum { RegisterWords = VLEN * NR_CLUSTERS / 64 };
static uint64_t source_words[8 * RegisterWords] TEST_BUFFER;
static uint64_t result_words[8 * RegisterWords] TEST_BUFFER;

static void init_buffers(size_t words) {
  for (size_t i = 0; i < words; i++) {
    source_words[i] = UINT64_C(0x709d247ea80f6193) ^ (i * UINT64_C(0x0101030507090b0d));
    result_words[i] = ~source_words[i];
  }
}

///////////
// vmv1r //
///////////

// 1 whole register load
void TEST_CASE1(void) {
  init_buffers(RegisterWords);
  // Set vl and vtype to super short values
  VSET(1, e64, m2);
  // Initialize register + neighbours to pattern value
  VCLEAR(v16);
  // Load a buffer from memory - whole register load
  asm volatile("vl1re8.v v16, (%0)" :: "r"(source_words) : "memory");
  // Move the content to another register
  VMV_NR_V(1, v1, v16);
  // Check that the whole register was loaded
  asm volatile("vs1r.v v1, (%0)" :: "r"(result_words) : "memory");
  VMCMP(uint64_t, %lx, 0, result_words, source_words, RegisterWords);
}

///////////
// vmv2r //
///////////

// 2 whole registers load
void TEST_CASE2(void) {
  init_buffers(2 * RegisterWords);
  // Set vl and vtype to super short values
  VSET(1, e64, m4);
  // Initialize register + neighbours to pattern value
  VCLEAR(v16);
  // Load a buffer from memory - whole register load
  asm volatile("vl2re8.v v16, (%0)" :: "r"(source_words) : "memory");
  // Move the content to another register
  VMV_NR_V(2, v2, v16);
  // Check that the whole register was loaded
  asm volatile("vs2r.v v2, (%0)" :: "r"(result_words) : "memory");
  VMCMP(uint64_t, %lx, 1, result_words, source_words, 2 * RegisterWords);
}

///////////
// vmv4r //
///////////

// 4 whole registers load
void TEST_CASE3(void) {
  init_buffers(4 * RegisterWords);
  // Set vl and vtype to super short values
  VSET(1, e64, m8);
  // Initialize register + neighbours to pattern value
  VCLEAR(v16);
  // Load a buffer from memory - whole register load
  asm volatile("vl4re8.v v16, (%0)" :: "r"(source_words) : "memory");
  // Move the content to another register
  VMV_NR_V(4, v4, v16);
  // Check that the whole register was loaded
  asm volatile("vs4r.v v4, (%0)" :: "r"(result_words) : "memory");
  VMCMP(uint64_t, %lx, 2, result_words, source_words, 4 * RegisterWords);
}

///////////
// vmv8r //
///////////

// 8 whole registers load
void TEST_CASE4(void) {
  init_buffers(8 * RegisterWords);
  // Set vl and vtype to super short values
  VSET(1, e64, m8);
  // Initialize register + neighbours to pattern value
  VCLEAR(v16);
  VCLEAR(v24);
  // Load a buffer from memory - whole register load
  asm volatile("vl8re8.v v16, (%0)" :: "r"(source_words) : "memory");
  // Move the content to another register
  VMV_NR_V(8, v8, v16);
  // Check that the whole register was loaded
  asm volatile("vs8r.v v8, (%0)" :: "r"(result_words) : "memory");
  VMCMP(uint64_t, %lx, 3, result_words, source_words, 8 * RegisterWords);
}

////////////
// Others //
////////////

// Check with initial vl == 0
void TEST_CASE5(void) {
  init_buffers(RegisterWords);
  // Set vl and vtype to super short values
  VSET_ZERO(e64, m2);
  // Initialize register + neighbours to pattern value
  VCLEAR(v16);
  // Load a buffer from memory - whole register load
  asm volatile("vl1re8.v v16, (%0)" :: "r"(source_words) : "memory");
  // Move the content to another register
  VMV_NR_V(1, v1, v16);
  // Check that the whole register was loaded
  asm volatile("vs1r.v v1, (%0)" :: "r"(result_words) : "memory");
  VMCMP(uint64_t, %lx, 4, result_words, source_words, RegisterWords);
}

static void test_restart(int test, unsigned sew, size_t start) {
  init_buffers(RegisterWords);
  test_set_vl(1, sew, 1);
  asm volatile("vl1re8.v v16, (%0)\n\tvl1re8.v v1, (%1)"
               :: "r"(source_words), "r"(result_words) : "v16", "v1", "memory");
  size_t vstart;
  asm volatile("csrw vstart, %0" :: "r"(start) : "memory");
  VMV_NR_V(1, v1, v16);
  asm volatile("csrr %0, vstart" : "=r"(vstart) :: "memory");
  if (vstart != 0) {
    printf("Whole-register move case %d left vstart=%lu\n", test, (unsigned long)vstart);
    num_failed++;
    asm volatile("csrwi vstart, 0" ::: "memory");
  }
  asm volatile("vs1r.v v1, (%0)" :: "r"(result_words) : "memory");
  uint8_t *source_bytes = (uint8_t *)source_words;
  for (size_t i = 0; i < start * (sew / 8); i++) source_bytes[i] = (uint8_t)~source_bytes[i];
  VMCMP(uint64_t, %lx, test, result_words, source_words, RegisterWords);
}

// Test vstart
void TEST_CASE6(void) {
  test_restart(5, 8, NR_LANES * NR_CLUSTERS + 1);
  // The source was loaded with EEW=8, while this restart is in SEW=64 elements.
  test_restart(6, 64, NR_LANES * NR_CLUSTERS + 1);
  test_restart(7, 64, RegisterWords);
}

int main(void) {
  INIT_CHECK();
  enable_vec();

  TEST_CASE1();
  TEST_CASE2();
  TEST_CASE3();
  TEST_CASE4();
  TEST_CASE5();
  TEST_CASE6();

  EXIT_CHECK();
}
