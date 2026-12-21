// Modified version of:
// "RISC-V VECTOR EXP FUNCTION Version by Cristóbal Ramírez Lazo, "Barcelona
// 2019"" Find details on the original version below Author: Matteo Perotti
// <mperotti@iis.ee.ethz.ch>

//
// RISC-V VECTOR EXP FUNCTION Version by Cristóbal Ramírez Lazo, "Barcelona
// 2019" This RISC-V Vector implementation is based on the original code
// presented by Julien Pommier

/*
   AVX implementation of sin, cos, sincos, exp and log
   Based on "sse_mathfun.h", by Julien Pommier
   http://gruntthepeon.free.fr/ssemath/
   Copyright (C) 2012 Giovanni Garberoglio
   Interdisciplinary Laboratory for Computational Science (LISC)
   Fondazione Bruno Kessler and University of Trento
   via Sommarive, 18
   I-38123 Trento (Italy)
  This software is provided 'as-is', without any express or implied
  warranty.  In no event will the authors be held liable for any damages
  arising from the use of this software.
  Permission is granted to anyone to use this software for any purpose,
  including commercial applications, and to alter it and redistribute it
  freely, subject to the following restrictions:
  1. The origin of this software must not be misrepresented; you must not
     claim that you wrote the original software. If you use this software
     in a product, an acknowledgment in the product documentation would be
     appreciated but is not required.
  2. Altered source versions must be plainly marked as such, and must not be
     misrepresented as being the original software.
  3. This notice may not be removed or altered from any source distribution.
  (this is the zlib license)
*/

#include "exp.h"

void exp_1xf64_bmark(double *exponents, double *results, size_t len) {

  size_t avl = len;
  vfloat64m1_t exp_vec, res_vec;

#ifdef VCD_DUMP
  // Start dumping VCD
  event_trigger = +1;
#endif
  for (size_t vl = __riscv_vsetvl_e64m1(avl); avl > 0; avl -= vl) {
    // Strip-mine
    vl = __riscv_vsetvl_e64m1(avl);
    // Load vector
    exp_vec = __riscv_vle64_v_f64m1(exponents, vl);
    // Compute
    res_vec = __exp_1xf64(exp_vec, vl);
    // Store
    __riscv_vse64_v_f64m1(results, res_vec, vl);
    // Bump pointers
    exponents += vl;
    results += vl;
  }
#ifdef VCD_DUMP
  // Stop dumping VCD
  event_trigger = -1;
#endif
}

void exp_2xf32_bmark(float *exponents, float *results, size_t len) {

  size_t avl = len;
  vfloat32m1_t exp_vec, res_vec;

#ifdef VCD_DUMP
  // Start dumping VCD
  event_trigger = +1;
#endif
  for (size_t vl = __riscv_vsetvl_e32m1(avl); avl > 0; avl -= vl) {
    // Strip-mine
    vl = __riscv_vsetvl_e32m1(avl);
    // Load vector
    exp_vec = __riscv_vle32_v_f32m1(exponents, vl);
    // Compute
    res_vec = __exp_2xf32(exp_vec, vl);
    // Store
    __riscv_vse32_v_f32m1(results, res_vec, vl);
    // Bump pointers
    exponents += vl;
    results += vl;
  }
#ifdef VCD_DUMP
  // Stop dumping VCD
  event_trigger = -1;
#endif
}

// Intermix the instructions
// Unroll the loop and preload x
void exp_1xf64_asm_bmark(double *exponents, double *results, size_t len) {

  size_t avl = len;

  for (size_t vl; avl > 0; avl -= vl) {
    // Strip-mine
    asm volatile("vsetvli %0, %1, e64, m1, ta, ma" : "=r"(vl) : "r"(avl));

    // Compute

    // v30 x
    // v14 tmp3
    // v15 tmp
    // v0  mask
    // v16 tmp2
    // v17 z
    // v5  cephes_exp_p0
    // v20 y
    // v18 imm0
    // v19 tmpmv

    // During the first iteration, load the constants and input
    if (avl == len) {
      // Load vector
      asm volatile("vle64.v v30, (%0)" ::"r"(exponents));
      asm volatile("vfmv.v.f v31, %0" ::"f"(88.3762626647949) : "v31"); // exp_hi
      asm volatile("vfmin.vv     v30, v31, v30" ::: "v30");
      asm volatile("vfmv.v.f v1,  %0" ::"f"(-88.3762626647949) : "v1"); // exp_lo
      asm volatile("vfmax.vv     v30, v1, v30" ::: "v30");
      asm volatile("vfmv.v.f v2,  %0" ::"f"(1.44269504088896341)
                   : "v2");                                // cephes_LOG2EF
      asm volatile("vfmv.v.f v13, %0" ::"f"(0.5) : "v13"); // fx
      asm volatile("vfmacc.vv    v13, v30, v2" ::: "v13");
      asm volatile("vfmv.v.f v3,  %0" ::"f"(0.693359375) : "v3"); // cephes_exp_C1
      asm volatile("vfcvt.x.f.v  v14, v13" ::: "v14");
      asm volatile("vfmv.v.f v4,  %0" ::"f"(-2.12194440e-4) : "v4"); // cephes_exp_C2
      asm volatile("vfcvt.f.x.v  v15, v14" ::: "v15");
      asm volatile("vfmv.v.f v5,  %0" ::"f"(1.9875691500E-4) : "v5"); // cephes_exp_p0
      asm volatile("vmflt.vv v0, v13, v15" ::: "v0");
      asm volatile("vfmv.v.f v6,  %0" ::"f"(1.3981999507E-3) : "v6"); // cephes_exp_p1
      asm volatile("vmv.v.i  v12, 0" ::: "v12");                      // zero
      asm volatile("vfmv.v.f v11, %0" ::"f"(1.0) : "v11");            // one
      asm volatile("vmerge.vvm\tv16, v12, v11, v0" ::: "v16");
      asm volatile("vfmv.v.f v7,  %0" ::"f"(8.3334519073E-3) : "v7"); // cephes_exp_p2
      asm volatile("vfsub.vv v13, v15, v16" ::: "v13");
      asm volatile("vfmv.v.f v8,  %0" ::"f"(4.1665795894E-2) : "v8"); // cephes_exp_p3
      asm volatile("vfmul.vv v15, v13, v3" ::: "v15");
      asm volatile("vfmv.v.f v9,  %0" ::"f"(1.6666665459E-1) : "v9"); // cephes_exp_p4
      asm volatile("vfmul.vv v17, v13, v4" ::: "v17");
      asm volatile("vfmv.v.f v10, %0" ::"f"(5.0000001201E-1) : "v10"); // cephes_exp_p5
    } else {
      asm volatile("vfmin.vv     v30, v31, v30" ::: "v30");
      asm volatile("vfmax.vv     v30, v1, v30" ::: "v30");
      asm volatile("vfmv.v.f v13, %0" ::"f"(0.5) : "v13"); // fx
      asm volatile("vfmacc.vv    v13, v30, v2" ::: "v13");
      asm volatile("vfcvt.x.f.v  v14, v13" ::: "v14");
      asm volatile("vfcvt.f.x.v  v15, v14" ::: "v15");
      asm volatile("vmflt.vv v0, v13, v15" ::: "v0");
      asm volatile("vmerge.vvm\tv16, v12, v11, v0" ::: "v16");
      asm volatile("vfsub.vv v13, v15, v16" ::: "v13");
      asm volatile("vfmul.vv v15, v13, v3" ::: "v15");
      asm volatile("vfmul.vv v17, v13, v4" ::: "v17");
    }

    asm volatile("vfsub.vv v30, v30, v15" ::: "v30");
    asm volatile("vfsub.vv v30, v30, v17" ::: "v30");
    asm volatile("vfmul.vv v17, v30, v30" ::: "v17");

    asm volatile("vmv.v.v\tv20, v5" ::: "v20");
    asm volatile("vfmadd.vv\tv20, v30, v6" ::: "v20");
    asm volatile("vfmadd.vv\tv20, v30, v7" ::: "v20");
    asm volatile("vfmadd.vv\tv20, v30, v8" ::: "v20");
    asm volatile("vfmadd.vv\tv20, v30, v9" ::: "v20");
    asm volatile("vfmadd.vv\tv20, v30, v10" ::: "v20");
    asm volatile("vfmadd.vv\tv20, v17, v30" ::: "v20");

    // Preload vector
    if (avl - vl > 0) {
      asm volatile("vsetvli zero, %0, e64, m1, ta, ma" ::"r"(avl - vl));
      asm volatile("vle64.v v30, (%0)" ::"r"(exponents + vl));
      asm volatile("vsetvli zero, %0, e64, m1, ta, ma" ::"r"(vl));
    }

    asm volatile("vfadd.vv\tv20, v20, v11" ::: "v20");

    asm volatile("vfcvt.x.f.v  v18, v13" ::: "v18");
    asm volatile("vmv.v.x v19, %0" ::"r"(1023) : "v19");
    asm volatile("vadd.vv v18, v18, v19" ::: "v18");
    asm volatile("vmv.v.x v19, %0" ::"r"(52) : "v19");
    asm volatile("vsll.vv v18, v18, v19" ::: "v18");
    asm volatile("vfmul.vv v20, v20, v18" ::: "v20");

    // Store
    asm volatile("vse64.v v20, (%0)" ::"r"(results));

    // Bump pointers
    results += vl;
    exponents += vl;
  }
}

/*
    Base algorithm

    asm("vfmv.v.f v31, %0" :: "f" ( 88.3762626647949)   : "v31"); // exp_hi
    asm("vfmv.v.f v1,  %0" :: "f" (-88.3762626647949)   : "v1");  // exp_lo
    asm("vfmv.v.f v2,  %0" :: "f" (1.44269504088896341) : "v2");  //
   cephes_LOG2EF asm("vfmv.v.f v3,  %0" :: "f" (0.693359375)         : "v3"); //
   cephes_exp_C1 asm("vfmv.v.f v4,  %0" :: "f" (-2.12194440e-4)      : "v4"); //
   cephes_exp_C2 asm("vfmv.v.f v5,  %0" :: "f" (1.9875691500E-4)     : "v5"); //
   cephes_exp_p0 asm("vfmv.v.f v6,  %0" :: "f" (1.3981999507E-3)     : "v6"); //
   cephes_exp_p1 asm("vfmv.v.f v7,  %0" :: "f" (8.3334519073E-3)     : "v7"); //
   cephes_exp_p2 asm("vfmv.v.f v8,  %0" :: "f" (4.1665795894E-2)     : "v8"); //
   cephes_exp_p3 asm("vfmv.v.f v9,  %0" :: "f" (1.6666665459E-1)     : "v9"); //
   cephes_exp_p4 asm("vfmv.v.f v10, %0" :: "f" (5.0000001201E-1)     : "v10");
   // cephes_exp_p5 asm("vfmv.v.f v11, %0" :: "f" (1.0)                 :
   "v11"); // one asm("vmv.v.i  v12, 0"  ::                           : "v12");
   // zero asm("vfmv.v.f v13, %0" :: "f" (0.5)                 : "v13"); // fx

    asm("vfmin.vv     v30, v31, v30"    ::: "v30");
    asm("vfmax.vv     v30, v1, v30"     ::: "v30");
    asm("vfmacc.vv    v13, v30, v2"     ::: "v13");
    asm("vfcvt.x.f.v  v14, v13"         ::: "v14");
    asm("vfcvt.f.x.v  v15, v14"         ::: "v15");
    asm("vmflt.vv v0, v13, v15"         ::: "v0");
    asm("vmerge.vvm	v16, v12, v1, v0" ::: "v16");

    asm("vfsub.vv v13, v15, v6"  ::: "v13");
    asm("vfmul.vv v15, v13, v3"  ::: "v15");
    asm("vfmul.vv v17, v13, v4"  ::: "v17");
    asm("vfsub.vv v30, v30, v15" ::: "v30");
    asm("vfsub.vv v30, v30, v17" ::: "v30");
    asm("vfmul.vv v17, v30, v30" ::: "v17");

    asm("vfmadd.vv	v5, v30, v6"  ::: "v5");
    asm("vfmadd.vv	v5, v30, v7"  ::: "v5");
    asm("vfmadd.vv	v5, v30, v8"  ::: "v5");
    asm("vfmadd.vv	v5, v30, v9"  ::: "v5");
    asm("vfmadd.vv	v5, v30, v10" ::: "v5");
    asm("vfmadd.vv	v5, v17, v30" ::: "v5");
    asm("vfadd.vv	v5, v5, v11"      ::: "v5");

    asm("vfcvt.x.f.v  v18, v13" ::: "v18");
    asm("vmv.v.x v19, %0"       :: "r" (1023) : "v19");
    asm("vadd.vv v18, v18, v19" ::: "v8");
    asm("vmv.v.x v19, %0"       :: "r" (52) : "v19");
    asm("vsll.vv v18, v18, v19" ::: "v18");
    asm("vfmul.vv v5, v5, v18"  ::: "v5");
*/
