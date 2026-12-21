// Copyright 2023-2025 ETH Zurich and University of Bologna.
// Solderpad Hardware License, Version 0.51, see LICENSE for details.
// SPDX-License-Identifier: SHL-0.51
//
// Author: Matteo Perotti <mperotti@iis.ee.ethz.ch>

module sldu_op_dp import ara_pkg::*; import rvv_pkg::*; import cf_math_pkg::idx_width; #(
    parameter int unsigned NrLanes = 0
  ) (
    input  elen_t [NrLanes-1:0]           op_i,
    input  vew_e                          sew_i,
    input  logic                          slide_up_i,
    input  logic                          reduction_i,
    input  logic [idx_width(NrLanes)-1:0] reduction_stride_i,
    output elen_t [NrLanes-1:0]           op_o
  );

  localparam int unsigned NrElementWidths = int'(EW64) + 1;
  localparam int unsigned NrReductionSteps = idx_width(NrLanes);
  typedef logic [idx_width(NrElementWidths)-1:0] sew_index_t;

  elen_t [NrElementWidths-1:0] wrap_up, wrap_down;
  elen_t [NrLanes-1:0] slide_down;
  elen_t [NrLanes-1:0] rotate_up [NrReductionSteps];
  sew_index_t wrap_sew;

  assign wrap_sew = sew_index_t'(reduction_i ? EW64 : sew_i);

  // A slide by one moves full words between adjacent lanes. At the wraparound
  // lane, rotate the subwords within the word in the native register layout.
  for (genvar ew = 0; ew < NrElementWidths; ew++) begin : gen_wrap
    localparam vew_e Sew = vew_e'(ew);
    localparam int unsigned ElemBytes = 1 << ew;
    for (genvar b = 0; b < ELENB; b++) begin : gen_byte
      localparam vlen_t DstByte = shuffle_index(vlen_t'(b), 1, Sew);
      localparam vlen_t UpSrcByte =
        shuffle_index(vlen_t'((b + ELENB - ElemBytes) & (ELENB - 1)), 1, Sew);
      localparam vlen_t DownSrcByte =
        shuffle_index(vlen_t'((b + ElemBytes) & (ELENB - 1)), 1, Sew);

      assign wrap_up[ew][8*DstByte +: 8] = op_i[NrLanes-1][8*UpSrcByte +: 8];
      assign wrap_down[ew][8*DstByte +: 8] = op_i[0][8*DownSrcByte +: 8];
    end
  end

  // Reduction step zero uses the same lane rotation as an EW64 slide up by one.
  for (genvar lane = 0; lane < NrLanes; lane++) begin : gen_lane
    if (lane == 0) begin : gen_first
      assign rotate_up[0][lane] = wrap_up[wrap_sew];
    end else begin : gen_prev
      assign rotate_up[0][lane] = op_i[lane-1];
    end

    if (lane == NrLanes-1) begin : gen_last
      assign slide_down[lane] = wrap_down[wrap_sew];
    end else begin : gen_next
      assign slide_down[lane] = op_i[lane+1];
    end

    for (genvar step = 1; step < NrReductionSteps; step++) begin : gen_reduction
      localparam int unsigned SrcLane = (lane + NrLanes - (1 << step)) & (NrLanes - 1);
      assign rotate_up[step][lane] = op_i[SrcLane];
    end
  end

  always_comb begin
    op_o = '0;
    if (!reduction_i && !slide_up_i)
      op_o = slide_down;
    for (int step = 0; step < NrReductionSteps; step++) begin
      if ((reduction_i && reduction_stride_i[step]) ||
          (step == 0 && !reduction_i && slide_up_i))
        op_o |= rotate_up[step];
    end
  end

endmodule
