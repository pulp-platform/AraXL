// Copyright 2020-2025 ETH Zurich and University of Bologna.
//
// SPDX-License-Identifier: Apache-2.0
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//    http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

// Author: Matheus Cavalcante, ETH Zurich

#include <stdint.h>

#ifdef SPIKE
#include <stdio.h>
#else
#include "printf.h"
#endif

enum {
  SLIDE = 2,
  MAX_E64_M2_ELEMENTS = 2 * NR_CLUSTERS * VLEN / 64,
  ALIGNMENT = 4 * NR_LANES * NR_CLUSTERS,
};

static uint64_t source[MAX_E64_M2_ELEMENTS] __attribute__((aligned(ALIGNMENT), section(".l2")));
static uint64_t result_v8[MAX_E64_M2_ELEMENTS] __attribute__((aligned(ALIGNMENT), section(".l2")));
static uint64_t result_v12[MAX_E64_M2_ELEMENTS] __attribute__((aligned(ALIGNMENT), section(".l2")));

static int check_slidedown(uint64_t requested_vl, uint64_t vlmax) {
  const uint64_t sentinel = UINT64_C(0xdeadbeefdeadbeef);
  uint64_t vl;

  asm volatile(
      "vsetvli zero, %[vlmax], e64, m2, tu, ma\n\t"
      "vle64.v v2, (%[source])\n\t"
      "vmv.v.x v8, %[sentinel]\n\t"
      "vmv.v.x v12, %[sentinel]\n\t"
      "vsetvli %[vl], %[avl], e64, m2, tu, ma\n\t"
      "vslidedown.vx v8, v2, %[offset]\n\t"
      "vslidedown.vx v12, v2, %[offset]\n\t"
      "vsetvli zero, %[vlmax], e64, m2, tu, ma\n\t"
      "vse64.v v8, (%[result_v8])\n\t"
      "vse64.v v12, (%[result_v12])"
      : [vl] "=&r"(vl)
      : [vlmax] "r"(vlmax), [avl] "r"(requested_vl), [offset] "r"((uint64_t)SLIDE),
        [sentinel] "r"(sentinel), [source] "r"(source), [result_v8] "r"(result_v8),
        [result_v12] "r"(result_v12)
      : "memory", "v2", "v3", "v8", "v9", "v12", "v13");

  if (vl != requested_vl) {
    printf("Requested VL %lu, got %lu\n", requested_vl, vl);
    return 1;
  }

  for (uint64_t i = 0; i < vlmax; ++i) {
    uint64_t expected = sentinel;
    if (i < vl)
      expected = i + SLIDE < vlmax ? source[i + SLIDE] : 0;
    if (result_v8[i] != expected || result_v12[i] != expected) {
      printf("VL %lu, index %lu: expected %lx, v8 has %lx, v12 has %lx\n",
             vl, i, expected, result_v8[i], result_v12[i]);
      return 1;
    }
  }
  printf("PASSED vslidedown e64 m2, VL=%lu, VLMAX=%lu\n", vl, vlmax);
  return 0;
}

int main(void) {
  printf("Ariane says Hello!\n");

  uint64_t vlmax;
  asm volatile("vsetvli %0, zero, e64, m2, tu, ma" : "=r"(vlmax));
  if (vlmax != MAX_E64_M2_ELEMENTS) {
    printf("Expected VLMAX %d, got %lu\n", MAX_E64_M2_ELEMENTS, vlmax);
    return 1;
  }

  for (uint64_t i = 0; i < vlmax; ++i)
    source[i] = i + 1;

  const uint64_t lengths[] = {6, 8, 9, 46, 255, 256, vlmax - 1, vlmax};
  for (unsigned i = 0; i < sizeof(lengths) / sizeof(lengths[0]); ++i) {
    if (lengths[i] <= vlmax && check_slidedown(lengths[i], vlmax))
      return 1;
  }
  return 0;
}
