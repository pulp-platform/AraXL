// Copyright 2021 ETH Zurich and University of Bologna.
// Solderpad Hardware License, Version 0.51, see LICENSE for details.
// SPDX-License-Identifier: SHL-0.51
//
// Author: Matheus Cavalcante <matheusd@iis.ee.ethz.ch>
//         Basile Bougenot <bbougenot@student.ethz.ch>

#include "vector_macros.h"

void TEST_CASE1(void) {
  VSET(16, e8, m1);
  VLOAD_8(v2, 0xff, 0x00, 0xf0, 0x0f, 0xff, 0x00, 0xf0, 0x0f, 0xff, 0x00, 0xf0,
          0x0f, 0xff, 0x00, 0xf0, 0x0f);
  VLOAD_8(v3, 0xf2, 0x01, 0xf0, 0x0f, 0xf2, 0x01, 0xf0, 0x0f, 0xf2, 0x01, 0xf0,
          0x0f, 0xf2, 0x01, 0xf0, 0x0f);
  VCLEAR(v1);
  asm volatile("vmseq.vv v1, v2, v3");
  VCMP_MASK(1, v1, 0xcc, 0xcc);

  VSET(16, e16, m1);
  VLOAD_16(v2, 0xffff, 0x0000, 0xf0f0, 0x0f0f, 0xffff, 0x0000, 0xf0f0, 0x0f0f,
           0xffff, 0x0000, 0xf0f0, 0x0f0f, 0xffff, 0x0000, 0xf0f0, 0x0f0f);
  VLOAD_16(v3, 0xf2ff, 0x0100, 0xf0f0, 0x0f0f, 0xf2ff, 0x0100, 0xf0f0, 0x0f0f,
           0xf2ff, 0x0100, 0xf0f0, 0x0f0f, 0xf2ff, 0x0100, 0xf0f0, 0x0f0f);
  VCLEAR(v1);
  asm volatile("vmseq.vv v1, v2, v3");
  VCMP_MASK(2, v1, 0xcc, 0xcc);

  VSET(16, e32, m1);
  VLOAD_32(v2, 0xffffffff, 0x00000000, 0xf0f0f0f0, 0x0f0f0f0f, 0xffffffff,
           0x00000000, 0xf0f0f0f0, 0x0f0f0f0f, 0xffffffff, 0x00000000,
           0xf0f0f0f0, 0x0f0f0f0f, 0xffffffff, 0x00000000, 0xf0f0f0f0,
           0x0f0f0f0f);
  VLOAD_32(v3, 0xfff2ffff, 0x01000000, 0xf0f0f0f0, 0x0f0f0f0f, 0xfff2ffff,
           0x01000000, 0xf0f0f0f0, 0x0f0f0f0f, 0xfff2ffff, 0x01000000,
           0xf0f0f0f0, 0x0f0f0f0f, 0xfff2ffff, 0x01000000, 0xf0f0f0f0,
           0x0f0f0f0f);
  VCLEAR(v1);
  asm volatile("vmseq.vv v1, v2, v3");
  VCMP_MASK(3, v1, 0xcc, 0xcc);

  VSET(16, e64, m1);
  VLOAD_64(v2, 0xffffffffffffffff, 0x0000000000000000, 0xf0f0f0f0f0f0f0f0,
           0x0f0f0f0f0f0f0f0f, 0xffffffffffffffff, 0x0000000000000000,
           0xf0f0f0f0f0f0f0f0, 0x0f0f0f0f0f0f0f0f, 0xffffffffffffffff,
           0x0000000000000000, 0xf0f0f0f0f0f0f0f0, 0x0f0f0f0f0f0f0f0f,
           0xffffffffffffffff, 0x0000000000000000, 0xf0f0f0f0f0f0f0f0,
           0x0f0f0f0f0f0f0f0f);
  VLOAD_64(v3, 0xfff2ffffffffffff, 0x0100000000000000, 0xf0f0f0f0f0f0f0f0,
           0x0f0f0f0f0f0f0f0f, 0xfff2ffffffffffff, 0x0100000000000000,
           0xf0f0f0f0f0f0f0f0, 0x0f0f0f0f0f0f0f0f, 0xfff2ffffffffffff,
           0x0100000000000000, 0xf0f0f0f0f0f0f0f0, 0x0f0f0f0f0f0f0f0f,
           0xfff2ffffffffffff, 0x0100000000000000, 0xf0f0f0f0f0f0f0f0,
           0x0f0f0f0f0f0f0f0f);
  VCLEAR(v1);
  asm volatile("vmseq.vv v1, v2, v3");
  VCMP_MASK(4, v1, 0xcc, 0xcc);
};

void TEST_CASE2(void) {
  VSET(16, e8, m1);
  VLOAD_8(v2, 0xff, 0x00, 0xf0, 0x0f, 0xff, 0x00, 0xf0, 0x0f, 0xff, 0x00, 0xf0,
          0x0f, 0xff, 0x00, 0xf0, 0x0f);
  VLOAD_8(v3, 0xf2, 0x01, 0xf0, 0x0f, 0xf2, 0x01, 0xf0, 0x0f, 0xf2, 0x01, 0xf0,
          0x0f, 0xf2, 0x01, 0xf0, 0x0f);
  VLOAD_MASK_8(v0, 0xaa, 0xaa);
  VCLEAR(v1);
  asm volatile("vmseq.vv v1, v2, v3, v0.t");
  VCMP_MASK(5, v1, 0x88, 0x88);

  VSET(16, e16, m1);
  VLOAD_16(v2, 0xffff, 0x0000, 0xf0f0, 0x0f0f, 0xffff, 0x0000, 0xf0f0, 0x0f0f,
           0xffff, 0x0000, 0xf0f0, 0x0f0f, 0xffff, 0x0000, 0xf0f0, 0x0f0f);
  VLOAD_16(v3, 0xf2ff, 0x0100, 0xf0f0, 0x0f0f, 0xf2ff, 0x0100, 0xf0f0, 0x0f0f,
           0xf2ff, 0x0100, 0xf0f0, 0x0f0f, 0xf2ff, 0x0100, 0xf0f0, 0x0f0f);
  VLOAD_MASK_8(v0, 0xaa, 0xaa);
  VCLEAR(v1);
  asm volatile("vmseq.vv v1, v2, v3, v0.t");
  VCMP_MASK(6, v1, 0x88, 0x88);

  VSET(16, e32, m1);
  VLOAD_32(v2, 0xffffffff, 0x00000000, 0xf0f0f0f0, 0x0f0f0f0f, 0xffffffff,
           0x00000000, 0xf0f0f0f0, 0x0f0f0f0f, 0xffffffff, 0x00000000,
           0xf0f0f0f0, 0x0f0f0f0f, 0xffffffff, 0x00000000, 0xf0f0f0f0,
           0x0f0f0f0f);
  VLOAD_32(v3, 0xfff2ffff, 0x01000000, 0xf0f0f0f0, 0x0f0f0f0f, 0xfff2ffff,
           0x01000000, 0xf0f0f0f0, 0x0f0f0f0f, 0xfff2ffff, 0x01000000,
           0xf0f0f0f0, 0x0f0f0f0f, 0xfff2ffff, 0x01000000, 0xf0f0f0f0,
           0x0f0f0f0f);
  VLOAD_MASK_8(v0, 0xaa, 0xaa);
  VCLEAR(v1);
  asm volatile("vmseq.vv v1, v2, v3, v0.t");
  VCMP_MASK(7, v1, 0x88, 0x88);

  VSET(16, e64, m1);
  VLOAD_64(v2, 0xffffffffffffffff, 0x0000000000000000, 0xf0f0f0f0f0f0f0f0,
           0x0f0f0f0f0f0f0f0f, 0xffffffffffffffff, 0x0000000000000000,
           0xf0f0f0f0f0f0f0f0, 0x0f0f0f0f0f0f0f0f, 0xffffffffffffffff,
           0x0000000000000000, 0xf0f0f0f0f0f0f0f0, 0x0f0f0f0f0f0f0f0f,
           0xffffffffffffffff, 0x0000000000000000, 0xf0f0f0f0f0f0f0f0,
           0x0f0f0f0f0f0f0f0f);
  VLOAD_64(v3, 0xfff2ffffffffffff, 0x0100000000000000, 0xf0f0f0f0f0f0f0f0,
           0x0f0f0f0f0f0f0f0f, 0xfff2ffffffffffff, 0x0100000000000000,
           0xf0f0f0f0f0f0f0f0, 0x0f0f0f0f0f0f0f0f, 0xfff2ffffffffffff,
           0x0100000000000000, 0xf0f0f0f0f0f0f0f0, 0x0f0f0f0f0f0f0f0f,
           0xfff2ffffffffffff, 0x0100000000000000, 0xf0f0f0f0f0f0f0f0,
           0x0f0f0f0f0f0f0f0f);
  VLOAD_MASK_8(v0, 0xaa, 0xaa);
  VCLEAR(v1);
  asm volatile("vmseq.vv v1, v2, v3, v0.t");
  VCMP_MASK(8, v1, 0x88, 0x88);
};

void TEST_CASE3(void) {
  const uint64_t scalar = 0x00000000ffffffff;

  VSET(16, e8, m1);
  VLOAD_8(v2, 0xff, 0x00, 0xf0, 0x0f, 0xff, 0x00, 0xf0, 0x0f, 0xff, 0x00, 0xf0,
          0x0f, 0xff, 0x00, 0xf0, 0x0f);
  VCLEAR(v1);
  asm volatile("vmseq.vx v1, v2, %[A]" ::[A] "r"(scalar));
  VCMP_MASK(9, v1, 0x11, 0x11);

  VSET(16, e16, m1);
  VLOAD_16(v2, 0xffff, 0x0000, 0xf0f0, 0x0f0f, 0xffff, 0x0000, 0xf0f0, 0x0f0f,
           0xffff, 0x0000, 0xf0f0, 0x0f0f, 0xffff, 0x0000, 0xf0f0, 0x0f0f);
  VCLEAR(v1);
  asm volatile("vmseq.vx v1, v2, %[A]" ::[A] "r"(scalar));
  VCMP_MASK(10, v1, 0x11, 0x11);

  VSET(16, e32, m1);
  VLOAD_32(v2, 0xffffffff, 0x00000000, 0xf0f0f0f0, 0x0f0f0f0f, 0xffffffff,
           0x00000000, 0xf0f0f0f0, 0x0f0f0f0f, 0xffffffff, 0x00000000,
           0xf0f0f0f0, 0x0f0f0f0f, 0xffffffff, 0x00000000, 0xf0f0f0f0,
           0x0f0f0f0f);
  VCLEAR(v1);
  asm volatile("vmseq.vx v1, v2, %[A]" ::[A] "r"(scalar));
  VCMP_MASK(11, v1, 0x11, 0x11);

  VSET(16, e64, m1);
  VLOAD_64(v2, 0xffffffffffffffff, 0x0000000000000000, 0xf0f0f0f0f0f0f0f0,
           0x0f0f0f0f0f0f0f0f, 0xffffffffffffffff, 0x0000000000000000,
           0xf0f0f0f0f0f0f0f0, 0x0f0f0f0f0f0f0f0f, 0xffffffffffffffff,
           0x0000000000000000, 0xf0f0f0f0f0f0f0f0, 0x0f0f0f0f0f0f0f0f,
           0xffffffffffffffff, 0x0000000000000000, 0xf0f0f0f0f0f0f0f0,
           0x0f0f0f0f0f0f0f0f);
  VCLEAR(v1);
  asm volatile("vmseq.vx v1, v2, %[A]" ::[A] "r"(scalar));
  VCMP_MASK(12, v1, 0x00, 0x00);
};

void TEST_CASE4(void) {
  const uint64_t scalar = 0x00000000ffffffff;

  VSET(16, e8, m1);
  VLOAD_8(v2, 0xff, 0x00, 0xf0, 0x0f, 0xff, 0x00, 0xf0, 0x0f, 0xff, 0x00, 0xf0,
          0x0f, 0xff, 0x00, 0xf0, 0x0f);
  VLOAD_MASK_8(v0, 0x10, 0x10);
  VCLEAR(v1);
  asm volatile("vmseq.vx v1, v2, %[A], v0.t" ::[A] "r"(scalar));
  VCMP_MASK(13, v1, 0x10, 0x10);

  VSET(16, e16, m1);
  VLOAD_16(v2, 0xffff, 0x0000, 0xf0f0, 0x0f0f, 0xffff, 0x0000, 0xf0f0, 0x0f0f,
           0xffff, 0x0000, 0xf0f0, 0x0f0f, 0xffff, 0x0000, 0xf0f0, 0x0f0f);
  VLOAD_MASK_8(v0, 0x10, 0x10);
  VCLEAR(v1);
  asm volatile("vmseq.vx v1, v2, %[A], v0.t" ::[A] "r"(scalar));
  VCMP_MASK(14, v1, 0x10, 0x10);

  VSET(16, e32, m1);
  VLOAD_32(v2, 0xffffffff, 0x00000000, 0xf0f0f0f0, 0x0f0f0f0f, 0xffffffff,
           0x00000000, 0xf0f0f0f0, 0x0f0f0f0f, 0xffffffff, 0x00000000,
           0xf0f0f0f0, 0x0f0f0f0f, 0xffffffff, 0x00000000, 0xf0f0f0f0,
           0x0f0f0f0f);
  VLOAD_MASK_8(v0, 0x10, 0x10);
  VCLEAR(v1);
  asm volatile("vmseq.vx v1, v2, %[A], v0.t" ::[A] "r"(scalar));
  VCMP_MASK(15, v1, 0x10, 0x10);

  VSET(16, e64, m1);
  VLOAD_64(v2, 0xffffffffffffffff, 0x0000000000000000, 0xf0f0f0f0f0f0f0f0,
           0x0f0f0f0f0f0f0f0f, 0xffffffffffffffff, 0x0000000000000000,
           0xf0f0f0f0f0f0f0f0, 0x0f0f0f0f0f0f0f0f, 0xffffffffffffffff,
           0x0000000000000000, 0xf0f0f0f0f0f0f0f0, 0x0f0f0f0f0f0f0f0f,
           0xffffffffffffffff, 0x0000000000000000, 0xf0f0f0f0f0f0f0f0,
           0x0f0f0f0f0f0f0f0f);
  VLOAD_MASK_8(v0, 0x10, 0x10);
  VCLEAR(v1);
  asm volatile("vmseq.vx v1, v2, %[A], v0.t" ::[A] "r"(scalar));
  VCMP_MASK(16, v1, 0x00, 0x00);
};

void TEST_CASE5(void) {
  VSET(16, e8, m1);
  VLOAD_8(v2, 0x0f, 0x00, 0xf0, 0x0f, 0x0f, 0x00, 0xf0, 0x0f, 0x0f, 0x00, 0xf0,
          0x0f, 0x0f, 0x00, 0xf0, 0x0f);
  VCLEAR(v1);
  asm volatile("vmseq.vi v1, v2, 15");
  VCMP_MASK(17, v1, 0x99, 0x99);

  VSET(16, e16, m1);
  VLOAD_16(v2, 0x000f, 0x0000, 0xf0f0, 0x0f0f, 0x000f, 0x0000, 0xf0f0, 0x0f0f,
           0x000f, 0x0000, 0xf0f0, 0x0f0f, 0x000f, 0x0000, 0xf0f0, 0x0f0f);
  VCLEAR(v1);
  asm volatile("vmseq.vi v1, v2, 15");
  VCMP_MASK(18, v1, 0x11, 0x11);

  VSET(16, e32, m1);
  VLOAD_32(v2, 0x0000000f, 0x00000000, 0xf0f0f0f0, 0x0f0f0f0f, 0x0000000f,
           0x00000000, 0xf0f0f0f0, 0x0f0f0f0f, 0x0000000f, 0x00000000,
           0xf0f0f0f0, 0x0f0f0f0f, 0x0000000f, 0x00000000, 0xf0f0f0f0,
           0x0f0f0f0f);
  VCLEAR(v1);
  asm volatile("vmseq.vi v1, v2, 15");
  VCMP_MASK(19, v1, 0x11, 0x11);

  VSET(16, e64, m1);
  VLOAD_64(v2, 0x000000000000000f, 0x0000000000000000, 0xf0f0f0f0f0f0f0f0,
           0x0f0f0f0f0f0f0f0f, 0x000000000000000f, 0x0000000000000000,
           0xf0f0f0f0f0f0f0f0, 0x0f0f0f0f0f0f0f0f, 0x000000000000000f,
           0x0000000000000000, 0xf0f0f0f0f0f0f0f0, 0x0f0f0f0f0f0f0f0f,
           0x000000000000000f, 0x0000000000000000, 0xf0f0f0f0f0f0f0f0,
           0x0f0f0f0f0f0f0f0f);
  VCLEAR(v1);
  asm volatile("vmseq.vi v1, v2, 15");
  VCMP_MASK(20, v1, 0x11, 0x11);
};

void TEST_CASE6(void) {
  VSET(16, e8, m1);
  VLOAD_8(v2, 0x0f, 0x00, 0xf0, 0x0f, 0x0f, 0x00, 0xf0, 0x0f, 0x0f, 0x00, 0xf0,
          0x0f, 0x0f, 0x00, 0xf0, 0x0f);
  VLOAD_MASK_8(v0, 0x10, 0x10);
  VCLEAR(v1);
  asm volatile("vmseq.vi v1, v2, 15, v0.t");
  VCMP_MASK(21, v1, 0x10, 0x10);

  VSET(16, e16, m1);
  VLOAD_16(v2, 0x000f, 0x0000, 0xf0f0, 0x0f0f, 0x000f, 0x0000, 0xf0f0, 0x0f0f,
           0x000f, 0x0000, 0xf0f0, 0x0f0f, 0x000f, 0x0000, 0xf0f0, 0x0f0f);
  VLOAD_MASK_8(v0, 0x10, 0x10);
  VCLEAR(v1);
  asm volatile("vmseq.vi v1, v2, 15, v0.t");
  VCMP_MASK(22, v1, 0x10, 0x10);

  VSET(16, e32, m1);
  VLOAD_32(v2, 0x0000000f, 0x00000000, 0xf0f0f0f0, 0x0f0f0f0f, 0x0000000f,
           0x00000000, 0xf0f0f0f0, 0x0f0f0f0f, 0x0000000f, 0x00000000,
           0xf0f0f0f0, 0x0f0f0f0f, 0x0000000f, 0x00000000, 0xf0f0f0f0,
           0x0f0f0f0f);
  VLOAD_MASK_8(v0, 0x10, 0x10);
  VCLEAR(v1);
  asm volatile("vmseq.vi v1, v2, 15, v0.t");
  VCMP_MASK(23, v1, 0x10, 0x10);

  VSET(16, e64, m1);
  VLOAD_64(v2, 0x000000000000000f, 0x0000000000000000, 0xf0f0f0f0f0f0f0f0,
           0x0f0f0f0f0f0f0f0f, 0x000000000000000f, 0x0000000000000000,
           0xf0f0f0f0f0f0f0f0, 0x0f0f0f0f0f0f0f0f, 0x000000000000000f,
           0x0000000000000000, 0xf0f0f0f0f0f0f0f0, 0x0f0f0f0f0f0f0f0f,
           0x000000000000000f, 0x0000000000000000, 0xf0f0f0f0f0f0f0f0,
           0x0f0f0f0f0f0f0f0f);
  VLOAD_MASK_8(v0, 0x10, 0x10);
  VCLEAR(v1);
  asm volatile("vmseq.vi v1, v2, 15, v0.t");
  VCMP_MASK(24, v1, 0x10, 0x10);
};

void TEST_CASE7(void) {
  VSET(16, e8, m1);
  VLOAD_8(v2, 0xff, 0x00, 0xf0, 0x0f, 0xff, 0x00, 0xf0, 0x0f, 0xff, 0x00, 0xf0,
          0x0f, 0xff, 0x00, 0xf0, 0x0f);
  VLOAD_8(v3, 0xf2, 0x01, 0xf0, 0x0f, 0xf2, 0x01, 0xf0, 0x0f, 0xf2, 0x01, 0xf0,
          0x0f, 0xf2, 0x01, 0xf0, 0x0f);
  VLOAD_MASK_8(v0, 0xaa, 0xaa);
  VCLEAR_AT_ONE(v1);
  asm volatile("vmseq.vv v1, v2, v3, v0.t");
  VCMP_MASK(25, v1, 0xdd, 0xdd);

  VSET(16, e16, m1);
  VLOAD_16(v2, 0xffff, 0x0000, 0xf0f0, 0x0f0f, 0xffff, 0x0000, 0xf0f0, 0x0f0f,
           0xffff, 0x0000, 0xf0f0, 0x0f0f, 0xffff, 0x0000, 0xf0f0, 0x0f0f);
  VLOAD_16(v3, 0xf2ff, 0x0100, 0xf0f0, 0x0f0f, 0xf2ff, 0x0100, 0xf0f0, 0x0f0f,
           0xf2ff, 0x0100, 0xf0f0, 0x0f0f, 0xf2ff, 0x0100, 0xf0f0, 0x0f0f);
  VLOAD_MASK_8(v0, 0xaa, 0xaa);
  VCLEAR_AT_ONE(v1);
  asm volatile("vmseq.vv v1, v2, v3, v0.t");
  VCMP_MASK(26, v1, 0xdd, 0xdd);

  VSET(16, e32, m1);
  VLOAD_32(v2, 0xffffffff, 0x00000000, 0xf0f0f0f0, 0x0f0f0f0f, 0xffffffff,
           0x00000000, 0xf0f0f0f0, 0x0f0f0f0f, 0xffffffff, 0x00000000,
           0xf0f0f0f0, 0x0f0f0f0f, 0xffffffff, 0x00000000, 0xf0f0f0f0,
           0x0f0f0f0f);
  VLOAD_32(v3, 0xfff2ffff, 0x01000000, 0xf0f0f0f0, 0x0f0f0f0f, 0xfff2ffff,
           0x01000000, 0xf0f0f0f0, 0x0f0f0f0f, 0xfff2ffff, 0x01000000,
           0xf0f0f0f0, 0x0f0f0f0f, 0xfff2ffff, 0x01000000, 0xf0f0f0f0,
           0x0f0f0f0f);
  VLOAD_MASK_8(v0, 0xaa, 0xaa);
  VCLEAR_AT_ONE(v1);
  asm volatile("vmseq.vv v1, v2, v3, v0.t");
  VCMP_MASK(27, v1, 0xdd, 0xdd);

  VSET(16, e64, m1);
  VLOAD_64(v2, 0xffffffffffffffff, 0x0000000000000000, 0xf0f0f0f0f0f0f0f0,
           0x0f0f0f0f0f0f0f0f, 0xffffffffffffffff, 0x0000000000000000,
           0xf0f0f0f0f0f0f0f0, 0x0f0f0f0f0f0f0f0f, 0xffffffffffffffff,
           0x0000000000000000, 0xf0f0f0f0f0f0f0f0, 0x0f0f0f0f0f0f0f0f,
           0xffffffffffffffff, 0x0000000000000000, 0xf0f0f0f0f0f0f0f0,
           0x0f0f0f0f0f0f0f0f);
  VLOAD_64(v3, 0xfff2ffffffffffff, 0x0100000000000000, 0xf0f0f0f0f0f0f0f0,
           0x0f0f0f0f0f0f0f0f, 0xfff2ffffffffffff, 0x0100000000000000,
           0xf0f0f0f0f0f0f0f0, 0x0f0f0f0f0f0f0f0f, 0xfff2ffffffffffff,
           0x0100000000000000, 0xf0f0f0f0f0f0f0f0, 0x0f0f0f0f0f0f0f0f,
           0xfff2ffffffffffff, 0x0100000000000000, 0xf0f0f0f0f0f0f0f0,
           0x0f0f0f0f0f0f0f0f);
  VLOAD_MASK_8(v0, 0xaa, 0xaa);
  VCLEAR_AT_ONE(v1);
  asm volatile("vmseq.vv v1, v2, v3, v0.t");
  VCMP_MASK(28, v1, 0xdd, 0xdd);
};

#define CHECK_LONG_MASK(casenum, datatype, width)                                                  \
  do {                                                                                             \
    static datatype input[125] __attribute__((aligned(4 * NR_LANES * NR_CLUSTERS)));               \
    static datatype direct[125] __attribute__((aligned(4 * NR_LANES * NR_CLUSTERS)));              \
    static datatype masked[125] __attribute__((aligned(4 * NR_LANES * NR_CLUSTERS)));              \
    uint64_t vl;                                                                                   \
    int failed = 0;                                                                                \
    for (uint64_t index = 0; index < 125; ++index)                                                 \
      input[index] = index % 7;                                                                    \
    asm volatile("vsetvli t0, %0, e" #width ", m1, ta, mu" : : "r"(125));                          \
    read_vl(vl);                                                                                   \
    asm volatile("vle" #width ".v v2, (%0)" : : "r"(input) : "memory");                            \
    asm volatile("vmseq.vi v0, v2, 0");                                                            \
    asm volatile("vmv.v.i v3, 0");                                                                 \
    asm volatile("vmerge.vim v4, v3, 1, v0");                                                      \
    asm volatile("vse" #width ".v v4, (%0)" : : "r"(direct) : "memory");                           \
    asm volatile("vmsleu.vi v0, v2, 2");                                                           \
    asm volatile("vmsleu.vi v1, v2, 4");                                                           \
    asm volatile("vmseq.vi v1, v2, 0, v0.t");                                                      \
    asm volatile("vmand.mm v0, v1, v1");                                                           \
    asm volatile("vmerge.vim v4, v3, 1, v0");                                                      \
    asm volatile("vse" #width ".v v4, (%0)" : : "r"(masked) : "memory");                           \
    asm volatile("fence" : : : "memory");                                                          \
    printf("Checking the results of the test case %d:\n", casenum);                                \
    for (uint64_t index = 0; index < vl; ++index) {                                                \
      datatype expected_direct = input[index] == 0;                                                \
      datatype expected_masked = input[index] == 0 || (input[index] > 2 && input[index] <= 4);     \
      if (direct[index] != expected_direct || masked[index] != expected_masked) {                  \
        printf("Index %d FAILED. Direct %d/%d, masked %d/%d.\n", (int)index, (int)direct[index],   \
               (int)expected_direct, (int)masked[index], (int)expected_masked);                    \
        num_failed++;                                                                              \
        failed = 1;                                                                                \
        break;                                                                                     \
      }                                                                                            \
    }                                                                                              \
    if (!failed)                                                                                   \
      printf("PASSED.\n");                                                                         \
  } while (0)

// Test to check proper use of masked arithmetic i.e. writing and reading mask operand from VRF
void TEST_CASE8(void) {
  CHECK_LONG_MASK(29, uint8_t, 8);
  CHECK_LONG_MASK(30, uint16_t, 16);
  CHECK_LONG_MASK(31, uint32_t, 32);
  CHECK_LONG_MASK(32, uint64_t, 64);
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
  TEST_CASE7();

  TEST_CASE8();

  EXIT_CHECK();
}
