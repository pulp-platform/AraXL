// Copyright 2026 ETH Zurich and University of Bologna.
// Solderpad Hardware License, Version 0.51, see LICENSE for details.
// SPDX-License-Identifier: SHL-0.51

#ifndef MASK_TEST_H
#define MASK_TEST_H

#include "vector_macros.h"

// A mask occupies one register independently of SEW/LMUL. Reserve v8 for the
// source and v0 for a predicate (or a second source for mask logical tests).
// Instruction execution, scalar/vector result checks and oracles stay in the
// instruction's .c file; callbacks may check either scalar or vector results.
#define MASK_TEST_BITS (VLEN * NR_CLUSTERS)
#define MASK_TEST_BYTES (MASK_TEST_BITS / 8)
#define MASK_TEST_ROUND_BITS (64 * NR_LANES * NR_CLUSTERS + 8)
#define MASK_TEST_TEST_BITS                                                    \
  ((MASK_TEST_ROUND_BITS > 2048) ? MASK_TEST_ROUND_BITS : 2048)
#define MASK_TEST_WINDOW_BITS                                                  \
  ((MASK_TEST_BITS < MASK_TEST_TEST_BITS) ? MASK_TEST_BITS                     \
                                          : MASK_TEST_TEST_BITS)
#define MASK_TEST_BUFFER                                                       \
  __attribute__((aligned(4 * NR_LANES * NR_CLUSTERS), section(".l2")))
#define MASK_TEST_RANDOM_CASES 64
#define MASK_TEST_SEED UINT32_C(0x6d35a2c1)

enum { MaskTestPair = 7, MaskTestLayout = 8, MaskTestMaximum = 9 };

typedef struct {
  unsigned pattern, sew, lmul;
  size_t avl, vl, pair_bit;
} mask_test_case_t;

typedef void (*mask_test_prepare_t)(unsigned pattern);
typedef void (*mask_test_visit_t)(const mask_test_case_t *test);

static uint8_t mask_test_source[MASK_TEST_BYTES] MASK_TEST_BUFFER;
static uint8_t mask_test_predicate[MASK_TEST_BYTES] MASK_TEST_BUFFER;
static uint8_t mask_test_result[MASK_TEST_BYTES] MASK_TEST_BUFFER;
static const char *mask_test_name;
static unsigned mask_test_checks, mask_test_failures;
static uint32_t mask_test_rng;

static void mask_test_begin(const char *name) {
  mask_test_name = name;
  mask_test_checks = mask_test_failures = 0;
  mask_test_rng = MASK_TEST_SEED;
}

static uint32_t mask_test_random(void) {
  mask_test_rng ^= mask_test_rng << 13;
  mask_test_rng ^= mask_test_rng >> 17;
  mask_test_rng ^= mask_test_rng << 5;
  return mask_test_rng;
}

static size_t mask_test_set_vl(size_t avl, unsigned sew, unsigned lmul) {
  size_t vl;
#define MASK_SET(W, M)                                                         \
  asm volatile("vsetvli %0, %1, e" #W ", m" #M ", tu, mu"                      \
               : "=r"(vl)                                                      \
               : "r"(avl)                                                      \
               : "memory")
#define MASK_WIDTH(W)                                                          \
  case W:                                                                      \
    if (lmul == 1) {                                                           \
      MASK_SET(W, 1);                                                          \
    } else {                                                                   \
      MASK_SET(W, 8);                                                          \
    }                                                                          \
    break
  switch (sew) {
    MASK_WIDTH(8);
    MASK_WIDTH(16);
    MASK_WIDTH(32);
    MASK_WIDTH(64);
  default:
    return 0;
  }
#undef MASK_WIDTH
#undef MASK_SET
  return vl;
}

static void mask_test_load_masks(size_t bits) {
  mask_test_set_vl(bits, 8, 8);
  asm volatile("vlm.v v8, (%0)\n\tvlm.v v0, (%1)" ::"r"(mask_test_source),
               "r"(mask_test_predicate)
               : "v8", "v0", "memory");
}

static void mask_test_check(const mask_test_case_t *test, const char *form,
                            uint64_t got, uint64_t expected) {
  ++mask_test_checks;
  if (got != expected && mask_test_failures++ < 12)
    printf("%s MASK FAIL check=%u pattern=%u e%u/m%u avl=%lu vl=%lu %s: "
           "got=%lu expected=%lu\n",
           mask_test_name, mask_test_checks, test->pattern, test->sew,
           test->lmul, (unsigned long)test->avl, (unsigned long)test->vl, form,
           (unsigned long)got, (unsigned long)expected);
}

static void mask_test_fill(uint8_t source, uint8_t predicate) {
  for (size_t b = 0; b < MASK_TEST_BYTES; ++b) {
    mask_test_source[b] = source;
    mask_test_predicate[b] = predicate;
  }
}

static void mask_test_pattern(unsigned pattern) {
  for (size_t b = 0; b < MASK_TEST_WINDOW_BITS / 8; ++b) {
    switch (pattern) {
    case 0:
    case 4:
      mask_test_source[b] = 0;
      mask_test_predicate[b] = 0xff;
      break;
    case 1:
    case 2:
      mask_test_source[b] = 0xff;
      mask_test_predicate[b] = pattern == 1 ? 0xff : 0;
      break;
    case 3:
      mask_test_source[b] = b & 1 ? 0x55 : 0xaa;
      mask_test_predicate[b] = b & 1 ? 0xaa : 0x55;
      break;
    default:
      mask_test_source[b] = mask_test_random();
      mask_test_predicate[b] = mask_test_random();
      break;
    }
  }
  if (pattern == 4) {
    const size_t round = NR_LANES * NR_CLUSTERS;
    for (size_t i = round - 1; i < MASK_TEST_WINDOW_BITS; i += round) {
      mask_test_source[i / 8] |= 1u << (i % 8);
      if (i + 1 < MASK_TEST_WINDOW_BITS)
        mask_test_source[(i + 1) / 8] |= 1u << ((i + 1) % 8);
    }
  }
}

static void mask_test_visit(mask_test_visit_t visit, unsigned pattern,
                            unsigned sew, unsigned lmul, size_t avl,
                            size_t pair_bit) {
  const mask_test_case_t test = {
      pattern, sew, lmul, avl, mask_test_set_vl(avl, sew, lmul), pair_bit};
  visit(&test);
}

static void mask_test_boundaries(mask_test_prepare_t prepare,
                                 mask_test_visit_t visit) {
  const size_t round = NR_LANES * NR_CLUSTERS;
  const size_t lengths[] = {0,
                            1,
                            3,
                            4,
                            5,
                            7,
                            8,
                            9,
                            15,
                            16,
                            17,
                            round - 1,
                            round,
                            round + 1,
                            16 * NR_CLUSTERS - 1,
                            16 * NR_CLUSTERS,
                            16 * NR_CLUSTERS + 1,
                            127,
                            128,
                            129,
                            191,
                            192,
                            193,
                            254,
                            255,
                            64 * round - 1,
                            64 * round,
                            64 * round + 1};
  for (unsigned pattern = 0; pattern < 6; ++pattern) {
    mask_test_pattern(pattern);
    prepare(pattern);
    mask_test_load_masks(MASK_TEST_WINDOW_BITS);
    for (unsigned sew = 8; sew <= 64; sew *= 2)
      for (unsigned lmul = 1; lmul <= 8; lmul += 7)
        for (size_t n = 0; n < sizeof(lengths) / sizeof(lengths[0]); ++n)
          mask_test_visit(visit, pattern, sew, lmul,
                          lengths[n] < MASK_TEST_WINDOW_BITS
                              ? lengths[n]
                              : MASK_TEST_WINDOW_BITS,
                          0);
    for (unsigned n = 0; n < MASK_TEST_RANDOM_CASES; ++n) {
      const size_t avl = mask_test_random() % (MASK_TEST_WINDOW_BITS + 1);
      const unsigned sew = 8u << (mask_test_random() % 4);
      const unsigned lmul = mask_test_random() & 1 ? 1 : 8;
      mask_test_visit(visit, pattern, sew, lmul, avl, 0);
    }
    printf("%s mask pattern=%u checks=%u failures=%u\n", mask_test_name,
           pattern, mask_test_checks, mask_test_failures);
  }
}

static void mask_test_pairs(mask_test_visit_t visit) {
  const size_t round = NR_LANES * NR_CLUSTERS;
  const size_t extra[] = {127,
                          128,
                          129,
                          191,
                          192,
                          193,
                          254,
                          255,
                          64 * round - 1,
                          64 * round,
                          MASK_TEST_WINDOW_BITS - 2};
  mask_test_fill(0, 0xff);
  size_t previous = 0;
  for (size_t n = 0; n < 2 * round + sizeof(extra) / sizeof(extra[0]); ++n) {
    const size_t hit = n < 2 * round ? n : extra[n - 2 * round];
    mask_test_source[previous / 8] = mask_test_source[(previous + 1) / 8] = 0;
    mask_test_predicate[previous / 8] = 0xff;
    previous = hit;
    mask_test_source[hit / 8] |= 1u << (hit % 8);
    mask_test_source[(hit + 1) / 8] |= 1u << ((hit + 1) % 8);
    mask_test_predicate[hit / 8] &= ~(1u << (hit % 8));
    mask_test_load_masks(MASK_TEST_WINDOW_BITS);
    // Neither bit active, first source bit active but masked out, both active.
    for (unsigned tail = 0; tail < 3; ++tail)
      mask_test_visit(visit, MaskTestPair, 8, 8, hit + tail, hit);
  }
}

static void mask_test_load_ordinary(unsigned sew) {
#define MASK_LOAD(W)                                                           \
  asm volatile("vle" #W ".v v8, (%0)\n\tvle" #W                                \
               ".v v0, (%1)" ::"r"(mask_test_source),                          \
               "r"(mask_test_predicate)                                        \
               : "v8", "v0", "memory")
  switch (sew) {
  case 8:
    MASK_LOAD(8);
    break;
  case 16:
    MASK_LOAD(16);
    break;
  case 32:
    MASK_LOAD(32);
    break;
  default:
    MASK_LOAD(64);
    break;
  }
#undef MASK_LOAD
}

static void mask_test_store_ordinary(unsigned sew, unsigned reg) {
#define MASK_STORE(W)                                                          \
  do {                                                                         \
    if (reg == 8)                                                              \
      asm volatile("vse" #W ".v v8, (%0)" ::"r"(mask_test_result) : "memory"); \
    else                                                                       \
      asm volatile("vse" #W ".v v0, (%0)" ::"r"(mask_test_result) : "memory"); \
  } while (0)
  switch (sew) {
  case 8:
    MASK_STORE(8);
    break;
  case 16:
    MASK_STORE(16);
    break;
  case 32:
    MASK_STORE(32);
    break;
  default:
    MASK_STORE(64);
    break;
  }
#undef MASK_STORE
}

static void mask_test_layout(mask_test_prepare_t prepare,
                             mask_test_visit_t visit,
                             void (*discard_result)(void)) {
  const size_t round = NR_LANES * NR_CLUSTERS;
  const size_t lengths[] = {1,     3,         4,   5,   round - 1,
                            round, round + 1, 127, 128, 255};
  for (unsigned sew = 8; sew <= 64; sew *= 2) {
    for (size_t b = 0; b < MASK_TEST_BYTES; ++b) {
      mask_test_source[b] = (uint8_t)(b * 37 + b / 11 + sew);
      mask_test_predicate[b] = (uint8_t)(b * 13 + b / 7 + 0x53);
    }
    prepare(MaskTestLayout);
    mask_test_set_vl(MASK_TEST_BYTES / (sew / 8), sew, 1);
    mask_test_load_ordinary(sew);
    for (size_t n = 0; n < sizeof(lengths) / sizeof(lengths[0]); ++n)
      mask_test_visit(visit, MaskTestLayout, sew, 1, lengths[n], 0);
    if (discard_result)
      discard_result();
    const size_t vl = mask_test_set_vl(MASK_TEST_BYTES / (sew / 8), sew, 1);
    const mask_test_case_t test = {MaskTestLayout, sew, 1, vl, vl, 0};
    for (unsigned reg = 0; reg <= 8; reg += 8) {
      for (size_t b = 0; b < MASK_TEST_BYTES; ++b)
        mask_test_result[b] = 0x6d;
      mask_test_store_ordinary(sew, reg);
      size_t bad = MASK_TEST_BYTES;
      for (size_t b = 0; b < MASK_TEST_BYTES; ++b) {
        const uint8_t expected =
            reg == 8 ? mask_test_source[b] : mask_test_predicate[b];
        if (mask_test_result[b] != expected) {
          bad = b;
          break;
        }
      }
      mask_test_check(&test,
                      reg == 8 ? "preserve v8 (first bad byte)"
                               : "preserve v0 (first bad byte)",
                      bad, MASK_TEST_BYTES);
    }
  }
}

// Each scalar visitor checks unmasked and masked results. Other mask tests may
// use the generators independently and supply their own expected check counts.
#define MASK_TEST_SCALAR_SWEEP_CHECKS                                          \
  (6 * (4 * 2 * 28 + MASK_TEST_RANDOM_CASES) * 2 +                             \
   (2 * NR_LANES * NR_CLUSTERS + 11) * 3 * 2)
#define MASK_TEST_SCALAR_LAYOUT_CHECKS (4 * (10 * 2 + 2))

static unsigned mask_test_finish(unsigned expected_checks) {
  if (mask_test_failures || mask_test_checks != expected_checks) {
    printf("%s_MASK_FAIL C=%u checks=%u expected=%u failures=%u\n",
           mask_test_name, NR_CLUSTERS, mask_test_checks, expected_checks,
           mask_test_failures);
    return 1;
  }
  printf("%s_MASK_PASS C=%u checks=%u seed=%x\n", mask_test_name, NR_CLUSTERS,
         mask_test_checks, MASK_TEST_SEED);
  return 0;
}

#endif
