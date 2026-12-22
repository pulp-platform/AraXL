// Copyright 2021 ETH Zurich and University of Bologna.
// Solderpad Hardware License, Version 0.51, see LICENSE for details.
// SPDX-License-Identifier: SHL-0.51
//
// Author: Matheus Cavalcante <matheusd@iis.ee.ethz.ch>

#ifndef __DATASET_H__
#define __DATASET_H__

#define SIZE 1024
#define L_SIZE 1024

// Match the wide AXI beat size when it exceeds the test buffers' usual alignment.
#if defined(NR_LANES) && defined(NR_CLUSTERS) && 4 * NR_LANES * NR_CLUSTERS > 128
#define VECTOR_TEST_ALIGNMENT (4 * NR_LANES * NR_CLUSTERS)
#else
#define VECTOR_TEST_ALIGNMENT 128
#endif
#define VECTOR_TEST_ALIGNED __attribute__((aligned(VECTOR_TEST_ALIGNMENT)))

static volatile uint64_t Au64[SIZE] VECTOR_TEST_ALIGNED;
static volatile uint32_t Au32[SIZE] VECTOR_TEST_ALIGNED;
static volatile uint16_t Au16[SIZE] VECTOR_TEST_ALIGNED;
static volatile uint8_t  Au8 [SIZE] VECTOR_TEST_ALIGNED;
static volatile int64_t  Ai64[SIZE] VECTOR_TEST_ALIGNED;
static volatile int32_t  Ai32[SIZE] VECTOR_TEST_ALIGNED;
static volatile int16_t  Ai16[SIZE] VECTOR_TEST_ALIGNED;
static volatile int8_t   Ai8 [SIZE] VECTOR_TEST_ALIGNED;
static volatile uint64_t Af64[SIZE] VECTOR_TEST_ALIGNED;
static volatile uint32_t Af32[SIZE] VECTOR_TEST_ALIGNED;
static volatile uint16_t Af16[SIZE] VECTOR_TEST_ALIGNED;

static volatile uint64_t Ru64[SIZE] VECTOR_TEST_ALIGNED;
static volatile uint32_t Ru32[SIZE] VECTOR_TEST_ALIGNED;
static volatile uint16_t Ru16[SIZE] VECTOR_TEST_ALIGNED;
static volatile uint8_t  Ru8 [SIZE] VECTOR_TEST_ALIGNED;
static volatile int64_t  Ri64[SIZE] VECTOR_TEST_ALIGNED;
static volatile int32_t  Ri32[SIZE] VECTOR_TEST_ALIGNED;
static volatile int16_t  Ri16[SIZE] VECTOR_TEST_ALIGNED;
static volatile int8_t   Ri8 [SIZE] VECTOR_TEST_ALIGNED;
static volatile uint64_t Rf64[SIZE] VECTOR_TEST_ALIGNED;
static volatile uint32_t Rf32[SIZE] VECTOR_TEST_ALIGNED;
static volatile uint16_t Rf16[SIZE] VECTOR_TEST_ALIGNED;

static volatile uint64_t Lu64[L_SIZE] VECTOR_TEST_ALIGNED;
static volatile uint32_t Lu32[L_SIZE] VECTOR_TEST_ALIGNED;
static volatile uint16_t Lu16[L_SIZE] VECTOR_TEST_ALIGNED;
static volatile uint8_t  Lu8 [L_SIZE] VECTOR_TEST_ALIGNED;

static volatile uint64_t Xf64[1] VECTOR_TEST_ALIGNED;
static volatile uint32_t Xf32[1] VECTOR_TEST_ALIGNED;
static volatile uint16_t Xf16[1] VECTOR_TEST_ALIGNED;

#undef VECTOR_TEST_ALIGNED
#undef VECTOR_TEST_ALIGNMENT
#undef SIZE

#endif  // __DATASET__H__
