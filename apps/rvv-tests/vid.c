// Copyright 2021 ETH Zurich and University of Bologna.
// Solderpad Hardware License, Version 0.51, see LICENSE for details.
// SPDX-License-Identifier: SHL-0.51
//
// Author: Matheus Cavalcante <matheusd@iis.ee.ethz.ch>
//         Basile Bougenot <bbougenot@student.ethz.ch>

#include "vector_macros.h"
#include "common_test.h"

typedef enum {
  VidUnmasked, VidAlternating, VidSparse, VidAllOff, VidPackedDest, VidToV0
} vid_form_t;

enum { VidMf2 = 0, VidRegisterE64 = VLEN * NR_CLUSTERS / 64 };
static uint8_t vid_result[VLEN * NR_CLUSTERS / 8 + 2 * VLEN + 32] TEST_BUFFER;
static uint8_t vid_predicate[VLEN * NR_CLUSTERS / 8] TEST_BUFFER;

static size_t set_vid_vl(size_t avl, unsigned sew, unsigned lmul) {
  if (lmul != VidMf2) return test_set_vl(avl, sew, lmul);
  size_t vl;
  asm volatile("vsetvli %0, %1, e8, mf2, tu, mu" : "=r"(vl) : "r"(avl) : "memory");
  return vl;
}

static void check_vid(size_t avl, size_t start, unsigned sew, unsigned lmul, vid_form_t form) {
  const size_t span = avl + 3;
  const unsigned bytes = sew / 8;
  const int masked = form != VidUnmasked && form != VidToV0;
  if (masked) {
    for (size_t b = 0; b < (span+7)/8; b++)
      vid_predicate[b] = form == VidAllOff || form == VidSparse ? 0 : (b & 1 ? 0x4c : 0xd6);
    if (form == VidSparse) {
      vid_predicate[0] = 1u << 5;
      vid_predicate[1] = 1;
      vid_predicate[2] = 1;
    }
    test_set_vl(span, 8, 8);
    asm volatile("vlm.v v0, (%0)" :: "r"(vid_predicate) : "v0", "memory");
  }

  if (form == VidPackedDest) {
    for (size_t i = 0; i < span*bytes; i++) vid_result[i] = 0xff;
    test_set_vl(span*sew, 8, 8);
    asm volatile("vlm.v v16, (%0)" :: "r"(vid_result) : "v16", "memory");
  } else {
    if (set_vid_vl(span, sew, lmul) != span) {
      num_failed++;
      return;
    }
    if (form == VidToV0) asm volatile("vmv.v.i v0, -1" ::: "v0", "memory");
    else asm volatile("vmv.v.i v16, -1" ::: "v16", "memory");
  }

  if (avl == 0) {
    VSET_ZERO(e8, m1);
  } else if (set_vid_vl(avl, sew, lmul) != avl) {
    num_failed++;
    return;
  }
  asm volatile("csrw vstart, %0" :: "r"(start) : "memory");
  if (masked) asm volatile("vid.v v16, v0.t" ::: "v16", "memory");
  else if (form == VidToV0) asm volatile("vid.v v0" ::: "v0", "memory");
  else asm volatile("vid.v v16" ::: "v16", "memory");

  size_t vstart;
  asm volatile("csrr %0, vstart" : "=r"(vstart) :: "memory");
  if (vstart != 0) {
    printf("vid failed to clear vstart=%lu\n", (unsigned long)vstart);
    num_failed++;
    // Keep later cases running even when this check fails.
    asm volatile("csrwi vstart, 0" ::: "memory");
  }

  set_vid_vl(span, sew, lmul);
  if (form == VidToV0) {
    asm volatile("vse8.v v0, (%0)" :: "r"(vid_result) : "memory");
  } else {
    switch (sew) {
    case 8: asm volatile("vse8.v v16, (%0)" :: "r"(vid_result) : "memory"); break;
    case 16: asm volatile("vse16.v v16, (%0)" :: "r"(vid_result) : "memory"); break;
    case 32: asm volatile("vse32.v v16, (%0)" :: "r"(vid_result) : "memory"); break;
    case 64: asm volatile("vse64.v v16, (%0)" :: "r"(vid_result) : "memory"); break;
    }
  }
  for (size_t i = 0; i < span; i++) {
    const int enabled = i >= start && i < avl && (!masked || (vid_predicate[i/8] & (1u << (i%8))));
    const uint64_t expected = enabled ? i : UINT64_MAX;
    for (unsigned b = 0; b < bytes; b++) {
      if (vid_result[i*bytes+b] != (uint8_t)(expected >> (8*b))) {
        printf("vid e%u lmul=%u VL=%lu vstart=%lu form=%u failed at index %lu byte %u: got %u expected %u\n",
               sew, lmul, (unsigned long)avl, (unsigned long)start, (unsigned)form,
               (unsigned long)i, b, vid_result[i*bytes+b], (uint8_t)(expected >> (8*b)));
        num_failed++;
        return;
      }
    }
  }
}

static void test_distributed_indices(void) {
  const size_t round = NR_LANES * NR_CLUSTERS;
  const size_t high_start = NR_CLUSTERS > 2 ? 2*VLEN+3 : 3*round+1;
  const int failures_before = num_failed;
  check_vid(17, 0, 8, 1, VidSparse);
  check_vid(0, 3, 8, 1, VidUnmasked);
  check_vid(7, 7, 8, 1, VidAlternating);
  check_vid(5, 0, 16, 1, VidAllOff);
  check_vid(round-1, 0, 16, 1, VidAlternating);
  check_vid(round+1, round-1, 16, 1, VidPackedDest);
  check_vid(2*round, 0, 32, 1, VidAlternating);
  check_vid(2*round+1, 0, 32, 1, VidUnmasked);
  check_vid(259, 0, 8, 1, VidUnmasked);
  check_vid(13, 5, 8, VidMf2, VidAlternating);
  check_vid(VidRegisterE64+3, VidRegisterE64-1, 64, 2, VidUnmasked);
  check_vid(high_start+3, high_start, 8, 8, VidUnmasked);
  check_vid(round+1, 0, 8, 1, VidToV0);
  if (num_failed == failures_before) printf("PASS vid distributed cases=13\n");
}

void TEST_CASE1() {
  VSET(16, e8, m1);
  __asm__ volatile("vid.v v1");
  VCMP_U8(1, v1, 0, 1, 2, 3, 4, 5, 6, 7);
  VSET(10, e8, m1);

  VLOAD_8(v1, 0b00001110, 0b00000111, 0b00010000, 0b01001011, 0b00110100,
          0b01111101, 0b11001100, 0b00011000, 0b01000111, 0b00010100);
  VSET(77, e8, m1);
  asm volatile("vid.v v2");
  VCMP_U8(2, v2, 0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17,
          18, 19, 20, 21, 22, 23, 24, 25, 26, 27, 28, 29, 30, 31, 32, 33, 34,
          35, 36, 37, 38, 39, 40, 41, 42, 43, 44, 45, 46, 47, 48, 49, 50, 51,
          52, 53, 54, 55, 56, 57, 58, 59, 60, 61, 62, 63, 64, 65, 66, 67, 68,
          69, 70, 71, 72, 73, 74, 75, 76);
}

void TEST_CASE2() {
  VSET(16, e8, m1);
  VLOAD_8(v0, 85, 0, 0, 0, 0, 0, 0, 0);
  VCLEAR(v1);
  __asm__ volatile("vid.v v1, v0.t");
  VCMP_U8(3, v1, 0, 0, 2, 0, 4, 0, 6, 0);
}

void TEST_CASE3() {
  test_distributed_indices();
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
