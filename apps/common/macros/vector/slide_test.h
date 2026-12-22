// Copyright 2026 ETH Zurich and University of Bologna.
// Solderpad Hardware License, Version 0.51, see LICENSE for details.
// SPDX-License-Identifier: SHL-0.51

#ifndef ARA_SLIDE_TEST_H
#define ARA_SLIDE_TEST_H

#include "common_test.h"
#include "vector_macros.h"
#include <stdbool.h>
#include <string.h>

#define SLIDE_BYTES (2 * NR_CLUSTERS * VLEN / 8)
#define SLIDE_GROUP_BYTES (4 * SLIDE_BYTES)
#define SLIDE_BUFFER TEST_BUFFER

typedef union {
  uint8_t e8[SLIDE_BYTES];
  uint16_t e16[SLIDE_BYTES / 2];
  uint32_t e32[SLIDE_BYTES / 4];
  uint64_t e64[SLIDE_BYTES / 8];
} slide_data_t;

static slide_data_t slide_source SLIDE_BUFFER;
static slide_data_t slide_result[2] SLIDE_BUFFER;
static uint8_t slide_mask[SLIDE_GROUP_BYTES / 8] SLIDE_BUFFER;
static uint8_t slide_group[SLIDE_GROUP_BYTES] SLIDE_BUFFER;
static unsigned slide_case_count;

enum slide_form {
  SLIDE_VX,
  SLIDE_VX_MASKED,
  SLIDE_VX_VLE_MASK,
  SLIDE_VI,
  SLIDE_VI_MASKED,
  SLIDE_VX_PAIR,
};

static size_t slide_set_vl(size_t avl, unsigned sew) {
  return test_set_vl(avl, sew == 8 || sew == 16 || sew == 32 ? sew : 64, 2);
}

static void slide_load(unsigned sew) {
#define LOAD(width) asm volatile("vle" #width ".v v2, (%0)" :: "r"(&slide_source) : "memory")
  switch (sew) {
    case 8: LOAD(8); break;
    case 16: LOAD(16); break;
    case 32: LOAD(32); break;
    default: LOAD(64); break;
  }
#undef LOAD
}

static void slide_store(unsigned sew) {
#define STORE(width)                                                                             \
  asm volatile("vse" #width ".v v4, (%0)\n\tvse" #width ".v v6, (%1)" ::                            \
               "r"(&slide_result[0]), "r"(&slide_result[1]) : "memory")
  switch (sew) {
    case 8: STORE(8); break;
    case 16: STORE(16); break;
    case 32: STORE(32); break;
    default: STORE(64); break;
  }
#undef STORE
}

static uint64_t slide_value(size_t index, uint64_t element_mask) {
  uint64_t value = (index * UINT64_C(0x9e3779b97f4a7c15) ^ (index >> 3) ^ (index >> 8))
                   & element_mask;
  // Reserve zero and the two destination sentinels so one cannot hide another.
  return value == 0 || value == 0x6d || value == 0xa7 ? 1 : value;
}

static void slide_prepare_source(unsigned sew, size_t length, uint64_t element_mask) {
  static unsigned initialized_sew;
  static size_t initialized_length;
  if (initialized_sew != sew) {
    initialized_sew = sew;
    initialized_length = 0;
  }

  // Values depend only on the element width and index. Extend the initialized
  // prefix when a case needs more elements at the same width.
  for (size_t i = initialized_length; i < length; ++i) {
    const uint64_t value = slide_value(i, element_mask);
    switch (sew) {
      case 8: slide_source.e8[i] = (uint8_t)value; break;
      case 16: slide_source.e16[i] = (uint16_t)value; break;
      case 32: slide_source.e32[i] = (uint32_t)value; break;
      default: slide_source.e64[i] = value; break;
    }
  }
  if (length > initialized_length)
    initialized_length = length;
}

static uint64_t slide_read_result(unsigned sew, unsigned dest, size_t index) {
  switch (sew) {
    case 8: return slide_result[dest].e8[index];
    case 16: return slide_result[dest].e16[index];
    case 32: return slide_result[dest].e32[index];
    default: return slide_result[dest].e64[index];
  }
}

static bool slide_mask_enabled(size_t index) {
  return (index + index / 3 + index / 8) % 5 < 3;
}

static void slide_execute(uint64_t offset, enum slide_form form) {
#define DO_IMMEDIATE(N, mask) asm volatile(SLIDE_OP ".vi v4, v2, " #N mask ::: "memory")
#define IMMEDIATE_CASES(mask)                                                                    \
  switch (offset) {                                                                             \
    case 0: DO_IMMEDIATE(0, mask); break;                                                        \
    case 1: DO_IMMEDIATE(1, mask); break;                                                        \
    case 3: DO_IMMEDIATE(3, mask); break;                                                        \
    case 31: DO_IMMEDIATE(31, mask); break;                                                      \
  }
  switch (form) {
    case SLIDE_VI:
      IMMEDIATE_CASES("")
      break;
    case SLIDE_VI_MASKED:
      IMMEDIATE_CASES(", v0.t")
      break;
    case SLIDE_VX_PAIR:
      // Both instructions read the same source and own different destinations.
      asm volatile(SLIDE_OP ".vx v4, v2, %0\n\t" SLIDE_OP ".vx v6, v2, %1" ::
                   "r"(offset), "r"(offset + 1) : "memory");
      break;
    case SLIDE_VX_MASKED:
    case SLIDE_VX_VLE_MASK:
      asm volatile(SLIDE_OP ".vx v4, v2, %0, v0.t" :: "r"(offset) : "memory");
      break;
    case SLIDE_VX:
      asm volatile(SLIDE_OP ".vx v4, v2, %0" :: "r"(offset) : "memory");
      break;
  }
#undef IMMEDIATE_CASES
#undef DO_IMMEDIATE
}

static void slide_check(unsigned sew, size_t vlmax, size_t vl, uint64_t offset,
                        enum slide_form form) {
  if (vl > vlmax)
    return;

  ++slide_case_count;
  const uint64_t element_mask = UINT64_MAX >> (64 - sew);
  const size_t check_vl = vl + 3 < vlmax ? vl + 3 : vlmax;
  const bool masked = form == SLIDE_VI_MASKED || form == SLIDE_VX_MASKED ||
                      form == SLIDE_VX_VLE_MASK;
  const bool immediate = form == SLIDE_VI || form == SLIDE_VI_MASKED;
  const bool pair = form == SLIDE_VX_PAIR;
  size_t source_vl = vl;
  if (!SLIDE_UP && offset < vlmax) {
    const size_t end = vl + offset + pair;
    source_vl = end < vlmax ? end : vlmax;
  }

  slide_prepare_source(sew, source_vl, element_mask);
  if (masked) {
    memset(slide_mask, 0, (vl + 7) / 8);
    for (size_t i = 0; i < vl; ++i)
      slide_mask[i / 8] |= (unsigned)slide_mask_enabled(i) << (i % 8);
  }

  slide_set_vl(source_vl, sew);
  slide_load(sew);
  slide_set_vl(check_vl, sew);
  asm volatile("vmv.v.x v4, %0\n\tvmv.v.x v6, %1" :: "r"(0x6d), "r"(0xa7) : "memory");
  if (form == SLIDE_VX_VLE_MASK) {
    VSET((vl + 7) / 8, e8, m1, tu, mu);
    asm volatile("vle8.v v0, (%0)" :: "r"(slide_mask) : "memory");
  }
  if (slide_set_vl(vl, sew) != vl) {
    printf("Unexpected VL for slide test\n");
    ++num_failed;
    return;
  }
  if (masked && form != SLIDE_VX_VLE_MASK)
    asm volatile("vlm.v v0, (%0)" :: "r"(slide_mask) : "memory");
  slide_execute(offset, form);
  slide_set_vl(check_vl, sew);
  slide_store(sew);

  for (unsigned dest = 0; dest < 1 + (unsigned)pair; ++dest) {
    const uint64_t stride = offset + dest;
    for (size_t i = 0; i < check_vl; ++i) {
      uint64_t expected = dest == 0 ? 0x6d : 0xa7;
      if (i < vl && (!masked || slide_mask_enabled(i))) {
        if (SLIDE_UP && i >= stride)
          expected = slide_value(i - stride, element_mask);
        if (!SLIDE_UP)
          expected = stride < vlmax - i ? slide_value(i + stride, element_mask) : 0;
      }
      const uint64_t actual = slide_read_result(sew, dest, i);
      if (actual != expected) {
        printf("Slide e%u vl=%lu offset=%lu mask=%u immediate=%u pair=%u, "
               "v%u[%lu]: expected 0x%lx, got 0x%lx\n",
               sew, (unsigned long)vl, (unsigned long)stride,
               (unsigned)masked, (unsigned)immediate, (unsigned)pair, 4 + 2 * dest, (unsigned long)i,
               (unsigned long)expected, (unsigned long)actual);
        ++num_failed;
        return;
      }
    }
  }
}

static void test_slide_mask_layout(void) {
  const size_t vlmax = slide_set_vl(SLIDE_BYTES, 32);
  const unsigned before = slide_case_count;
  // Exercise a zero-local-VL cluster and a partial tail after two cluster rounds.
  slide_check(32, vlmax, NR_LANES - 1, 1, SLIDE_VX_VLE_MASK);
  slide_check(32, vlmax, 2 * NR_LANES * NR_CLUSTERS + 1, 3, SLIDE_VX_VLE_MASK);
  printf("Slide mask layout checks completed (%u cases)\n", slide_case_count - before);
}

static uint8_t slide_group_value(size_t index) {
  return 0x80 | ((index ^ (index >> 7) ^ (index >> 11)) & 0x7f);
}

static void test_slide_streaming(void) {
  const size_t round = NR_LANES * NR_CLUSTERS;
  const size_t offset = 8 * round + 3;
  const size_t start = round + 2;
  const size_t vlmax = test_set_vl(SLIDE_GROUP_BYTES, 8, 8);
  const size_t vl = vlmax - 3;
  if (vlmax != SLIDE_GROUP_BYTES) {
    printf("Unexpected VLMAX for masked m8 slide: %lu\n", (unsigned long)vlmax);
    ++num_failed;
    return;
  }

  for (size_t i = 0; i < vlmax; ++i)
    slide_group[i] = slide_group_value(i);
  for (size_t byte = 0; byte < (vl + 7) / 8; ++byte)
    slide_mask[byte] = 0xa5 ^ (byte & 0x1f);

  asm volatile("vle8.v v8, (%0)" :: "r"(slide_group) : "memory");
  if (SLIDE_UP)
    asm volatile("vmv.v.x v16, %0" :: "r"(0x6d) : "memory");
  test_set_vl(vl, 8, 8);
  asm volatile("vlm.v v0, (%0)" :: "r"(slide_mask) : "memory");
  if (SLIDE_UP) {
    asm volatile("csrw vstart, %0\n\tvslideup.vx v16, v8, %1, v0.t" ::
                 "r"(start), "r"(offset) : "memory");
  } else {
    asm volatile("csrw vstart, %0\n\tvslidedown.vx v8, v8, %1, v0.t" ::
                 "r"(start), "r"(offset) : "memory");
  }
  size_t restart;
  asm volatile("csrr %0, vstart" : "=r"(restart));
  if (restart != 0) {
    printf("Masked m8 slide left vstart=%lu\n", (unsigned long)restart);
    ++num_failed;
    return;
  }
  test_set_vl(vlmax, 8, 8);
  if (SLIDE_UP)
    asm volatile("vse8.v v16, (%0)" :: "r"(slide_group) : "memory");
  else
    asm volatile("vse8.v v8, (%0)" :: "r"(slide_group) : "memory");

  for (size_t i = 0; i < vlmax; ++i) {
    const bool write = i >= start && i < vl && (slide_mask[i / 8] & (1u << (i % 8)));
    uint8_t expected;
    if (SLIDE_UP)
      expected = write && i >= offset ? slide_group_value(i - offset) : 0x6d;
    else if (write)
      expected = i + offset < vlmax ? slide_group_value(i + offset) : 0;
    else
      expected = slide_group_value(i);

    if (slide_group[i] != expected) {
      printf("Masked m8 slide element %lu: expected 0x%x, got 0x%x\n",
             (unsigned long)i, (unsigned)expected, (unsigned)slide_group[i]);
      ++num_failed;
      return;
    }
  }
  printf("Slide streaming checks completed (%lu elements)\n", (unsigned long)vlmax);
}

static void test_slide_boundaries(void) {
  const size_t round = NR_LANES * NR_CLUSTERS;
  for (unsigned sew = 8; sew <= 64; sew *= 2) {
    const size_t vlmax = slide_set_vl(SLIDE_BYTES, sew);
    // Check that the configured LMUL 2 capacity matches the test buffers.
    // The case lengths and out-of-range offsets use this VLMAX.
    if (vlmax != SLIDE_BYTES / (sew / 8)) {
      printf("Unexpected VLMAX for slide e%u: %lu\n", sew, (unsigned long)vlmax);
      ++num_failed;
      return;
    }

    // A zero offset copies each enabled source element to the same position.
    // Exercise the unmasked register form and the masked immediate form.
    slide_check(sew, vlmax, round + 1, 0, SLIDE_VX);
    slide_check(sew, vlmax, round + 1, 0, SLIDE_VI_MASKED);

    // At and beyond VLMAX, slide-up preserves every destination element.
    // Slide-down fills the enabled elements with zero and preserves the rest.
    slide_check(sew, vlmax, round + 1, vlmax, SLIDE_VX);
    slide_check(sew, vlmax, round + 1, vlmax + 1, SLIDE_VX_MASKED);
  }
  printf("Slide zero and out-of-range checks completed\n");

  for (unsigned sew = 8; sew <= 64; sew *= 2) {
    const size_t vlmax = slide_set_vl(SLIDE_BYTES, sew);
    const size_t word = round * (64 / sew);
    printf("Slide boundary checks e%u\n", sew);
    const uint64_t offsets[] = {
      1, 2, NR_LANES - 1, NR_LANES, NR_LANES + 1,
      round - 1, round, round + 1, 2 * round + 1,
      word - 1, word, word + 1
    };
    const size_t vl_values[] = {
      1, NR_LANES - 1, NR_LANES, NR_LANES + 1,
      round - 1, round, round + 1, 2 * round + 1,
      127, 128, 129, 191, 192, 193, 254, 255
    };

    // Use offset one to isolate VL boundaries from larger shifts.
    // Check partial lane groups, full cluster rounds, and tails after repeated rounds.
    for (size_t i = 0; i < sizeof(vl_values) / sizeof(*vl_values); ++i)
      slide_check(sew, vlmax, vl_values[i], 1, SLIDE_VX);

    // Cross lane, cluster round, and packed register word boundaries with register offsets.
    // Use a VL above each offset so slide-up writes elements beyond the preserved prefix.
    for (size_t i = 0; i < sizeof(offsets) / sizeof(*offsets); ++i) {
      bool already_tested = false;
      for (size_t earlier = 0; earlier < i; ++earlier)
        already_tested |= offsets[i] == offsets[earlier];
      if (!already_tested)
        slide_check(sew, vlmax, offsets[i] + round + 1, offsets[i], SLIDE_VX);
    }

    // Cover small immediate offsets and the largest encodable immediate, 31.
    // Run each offset with and without a mask to check both forms.
    const unsigned immediates[] = {1, 3, 31};
    for (size_t i = 0; i < sizeof(immediates) / sizeof(*immediates); ++i) {
      slide_check(sew, vlmax, round + 32, immediates[i], SLIDE_VI);
      slide_check(sew, vlmax, round + 32, immediates[i], SLIDE_VI_MASKED);
    }

    // Use a masked register offset with a partial final cluster round.
    // The destination checks cover active, masked-off, and tail elements.
    slide_check(sew, vlmax, round + 1, 3, SLIDE_VX_MASKED);

    // Issue offsets round minus one and round consecutively into separate destinations.
    // At SEW 64, this hands off from a ring-backed slide to a whole-word slide.
    slide_check(sew, vlmax, 2 * round + 1, round - 1, SLIDE_VX_PAIR);

    // Set the offset equal to VL to exercise the active-length boundary.
    // Slide-up preserves all active elements, while slide-down can read past VL.
    slide_check(sew, vlmax, round + 1, round + 1, SLIDE_VX);

    // Check one tail element at VL equal to VLMAX minus one, then fill the register group.
    // Slide-down checks zero fill when a source index reaches VLMAX in either case.
    slide_check(sew, vlmax, vlmax - 1, 3, SLIDE_VX);
    slide_check(sew, vlmax, vlmax, 1, SLIDE_VX);
  }
  printf("Slide boundary checks completed (%u cases)\n", slide_case_count);
  test_slide_mask_layout();
  test_slide_streaming();
}

#undef SLIDE_BUFFER
#undef SLIDE_GROUP_BYTES
#undef SLIDE_BYTES
#endif
