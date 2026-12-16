// Copyright 2021-2025 ETH Zurich and University of Bologna.
// Solderpad Hardware License, Version 0.51, see LICENSE for details.
// SPDX-License-Identifier: SHL-0.51
//
// Author: Matheus Cavalcante <matheusd@iis.ee.ethz.ch>
// Description:
// This is Ara's mask unit. It fetches operands from any one the lanes, and
// then sends back to them whether the elements are predicated or not.
// This unit is shared between all the functional units who can execute
// predicated instructions.

module masku import ara_pkg::*; import rvv_pkg::*; #(
    parameter  int  unsigned NrLanes = 0,
    parameter  type          vaddr_t = logic, // Type used to address vector register file elements
    // Dependant parameters. DO NOT CHANGE!
    localparam int  unsigned DataWidth = $bits(elen_t), // Width of the lane datapath
    localparam int  unsigned StrbWidth = DataWidth/8,
    localparam type          strb_t    = logic [StrbWidth-1:0] // Byte-strobe type
  ) (
    input  logic                                       clk_i,
    input  logic                                       rst_ni,
    input  id_cluster_t                                cluster_id_i,
    input  num_cluster_t                               num_clusters_i,
    // Interface with the main sequencer
    input  pe_req_t                                    pe_req_i,
    input  logic                                       pe_req_valid_i,
    input  logic     [NrVInsn-1:0]                     pe_vinsn_running_i,
    output logic                                       pe_req_ready_o,
    output pe_resp_t                                   pe_resp_o,
    output elen_t                                      result_scalar_o,
    output logic                                       result_scalar_valid_o,
    // Interface with the lanes
    input  elen_t    [NrLanes-1:0][NrMaskFUnits+2-1:0] masku_operand_i,
    input  logic     [NrLanes-1:0][NrMaskFUnits+2-1:0] masku_operand_valid_i,
    output logic     [NrLanes-1:0][NrMaskFUnits+2-1:0] masku_operand_ready_o,
    output logic     [NrLanes-1:0]                     masku_result_req_o,
    output vid_t     [NrLanes-1:0]                     masku_result_id_o,
    output vaddr_t   [NrLanes-1:0]                     masku_result_addr_o,
    output elen_t    [NrLanes-1:0]                     masku_result_wdata_o,
    output strb_t    [NrLanes-1:0]                     masku_result_be_o,
    input  logic     [NrLanes-1:0]                     masku_result_gnt_i,
    input  logic     [NrLanes-1:0]                     masku_result_final_gnt_i,
    // Interface with the sldu
    output iota_carry_t                                iota_tx_o,
    output logic                                       iota_tx_valid_o,
    input  logic                                       iota_tx_ready_i,
    input  vlen_cluster_t                              iota_rx_i,
    input  logic                                       iota_rx_valid_i,
    output logic                                       iota_rx_ready_o,
    // Interface with the VFUs
    output strb_t    [NrLanes-1:0]                     mask_o,
    output logic     [NrLanes-1:0]                     mask_valid_o,
    output logic                                       mask_valid_lane_o,
    input  logic     [NrLanes-1:0]                     lane_mask_ready_i,
    input  logic                                       vldu_mask_ready_i,
    input  logic                                       vstu_mask_ready_i,
    input  logic                                       sldu_mask_ready_i
  );

  import cf_math_pkg::idx_width;

  vlen_cluster_t cluster_round_mask;
  assign cluster_round_mask = (vlen_cluster_t'(NrLanes) << num_clusters_i) - 1;

  // Local Parameter VcpopParallelism and VfirstParallelism
  //
  // Description: Parameters VcpopParallelism and VfirstParallelism enable time multiplexing of vcpop.m and vfirst.m instruction.
  //
  // Legal range VcpopParallelism:   {16, 32, 64, 128, ... , DataWidth*NrLanes} // DataWidth = 64
  // Legal range VfirstParallelism: {16, 32, 64, 128, ... , DataWidth*NrLanes} // DataWidth = 64
  //
  // Execution time example for vcpop.m (similar for vfirst.m):
  // VcpopParallelism = 64; VLEN = 1024; vl = 1024
  // t_vcpop.m = VLEN/VcpopParallelism = 8 [Cycles]
  localparam int VcpopParallelism   = 16;
  localparam int VfirstParallelism = 16;
  // derived parameters
  localparam int MAX_VcpopParallelism_VFIRST = (VcpopParallelism > VfirstParallelism) ? VcpopParallelism : VfirstParallelism;
  localparam int N_SLICES_CPOP   = NrLanes * DataWidth / VcpopParallelism;
  localparam int N_SLICES_VFIRST = NrLanes * DataWidth / VfirstParallelism;
  // Check if parameters are within range
  if (((VcpopParallelism & (VcpopParallelism - 1)) != 0) || (VcpopParallelism < 8)) begin
    $fatal(1, "Parameter VcpopParallelism must be power of 2.");
  end else if (((VfirstParallelism & (VfirstParallelism - 1)) != 0) || (VfirstParallelism < 8)) begin
    $fatal(1, "Parameter VfirstParallelism must be power of 2.");
  end

  ////////////////
  //  Operands  //
  ////////////////

  // Information about which is the target FU of the request
  masku_fu_e masku_operand_fu;

  // ALU/FPU result
  elen_t [NrLanes-1:0] masku_operand_a_i;
  logic  [NrLanes-1:0] masku_operand_a_valid_i;
  logic  [NrLanes-1:0] masku_operand_a_ready_o;

  // Previous value of the destination vector register
  elen_t [NrLanes-1:0] masku_operand_b_i;
  logic  [NrLanes-1:0] masku_operand_b_valid_i;
  logic  [NrLanes-1:0] masku_operand_b_ready_o;

  // Mask
  elen_t [NrLanes-1:0] masku_operand_m_i;
  logic  [NrLanes-1:0] masku_operand_m_valid_i;
  logic  [NrLanes-1:0] masku_operand_m_ready_o;

  logic masku_operand_ready;

  // Insn-queue related signal
  pe_req_t vinsn_issue;

  for (genvar lane = 0; lane < NrLanes; lane++) begin: gen_unpack_masku_operands
    assign masku_operand_a_i[lane]       = masku_operand_i[lane][2 + masku_operand_fu];
    assign masku_operand_a_valid_i[lane] = masku_operand_valid_i[lane][2 + masku_operand_fu];
    for (genvar operand_fu = 0; operand_fu < NrMaskFUnits; operand_fu++) begin: gen_masku_operand_ready
      assign masku_operand_ready_o[lane][2 + operand_fu] = (masku_fu_e'(operand_fu) == masku_operand_fu) && masku_operand_a_ready_o[lane] && masku_operand_ready;
    end: gen_masku_operand_ready

    assign masku_operand_b_i[lane]        = masku_operand_i[lane][1];
    assign masku_operand_b_valid_i[lane]  = (vinsn_issue.op == VID) ? '1 : masku_operand_valid_i[lane][1];
    assign masku_operand_ready_o[lane][1] = masku_operand_b_ready_o[lane];

    assign masku_operand_m_i[lane]        = masku_operand_i[lane][0];
    assign masku_operand_m_valid_i[lane]  = masku_operand_valid_i[lane][0];
    assign masku_operand_ready_o[lane][0] = masku_operand_m_ready_o[lane] && masku_operand_ready;
  end: gen_unpack_masku_operands

  // counter to keep track of how many slices of the vcpop_operand have been processed
  logic [VcpopParallelism-1:0]       vcpop_slice;
  logic [VfirstParallelism-1:0]      vfirst_slice;

  ////////////////////////////////
  //  Vector instruction queue  //
  ////////////////////////////////

  // We store a certain number of in-flight vector instructions.
  // To avoid any hazards between masked vector instructions, the mask
  // unit is only capable of handling one vector instruction at a time.
  // Optimizing this unit is left as future work.

  localparam VInsnQueueDepth = MaskuInsnQueueDepth;

  struct packed {
    pe_req_t [VInsnQueueDepth-1:0] vinsn;

    // We also need to count how many instructions are queueing to be
    // issued/committed, to avoid accepting more instructions than
    // we can handle.
    logic [idx_width(VInsnQueueDepth)-1:0] issue_cnt;
    logic [idx_width(VInsnQueueDepth)-1:0] commit_cnt;
  } vinsn_queue_d, vinsn_queue_q;

  // Is the vector instruction queue full?
  logic vinsn_queue_full;
  assign vinsn_queue_full = (vinsn_queue_q.commit_cnt == VInsnQueueDepth);

  // Do we have a vector instruction ready to be issued?
  logic    vinsn_issue_valid;
  assign vinsn_issue       = vinsn_queue_q.vinsn[0];
  assign vinsn_issue_valid = (vinsn_queue_q.issue_cnt != '0);

  // Do we have a vector instruction with results being committed?
  pe_req_t vinsn_commit;
  logic    vinsn_commit_valid;
  assign vinsn_commit       = vinsn_queue_q.vinsn[0];
  assign vinsn_commit_valid = (vinsn_queue_q.commit_cnt != '0);

  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      vinsn_queue_q <= '0;
    end else begin
      vinsn_queue_q <= vinsn_queue_d;
    end
  end

  ///////////////////
  //  Mask queues  //
  ///////////////////

  localparam int unsigned MaskQueueDepth = 2;

  // There is a mask queue per lane, holding the operands that were not
  // yet used by the corresponding lane.

  // Mask queue
  strb_t [MaskQueueDepth-1:0][NrLanes-1:0] mask_queue_d, mask_queue_q;
  logic  [MaskQueueDepth-1:0][NrLanes-1:0] mask_queue_valid_d, mask_queue_valid_q;
  // We need two pointers in the mask queue. One pointer to
  // indicate with `strb_t` we are currently writing into (write_pnt),
  // and one pointer to indicate which `strb_t` we are currently
  // reading from and writing into the lanes (read_pnt).
  logic  [idx_width(MaskQueueDepth)-1:0]   mask_queue_write_pnt_d, mask_queue_write_pnt_q;
  logic  [idx_width(MaskQueueDepth)-1:0]   mask_queue_read_pnt_d, mask_queue_read_pnt_q;
  // We need to count how many valid elements are there in this mask queue.
  logic  [idx_width(MaskQueueDepth):0]     mask_queue_cnt_d, mask_queue_cnt_q;

  // Is the mask queue full?
  logic mask_queue_full;
  assign mask_queue_full = (mask_queue_cnt_q == MaskQueueDepth);
  // Is the mask queue empty?
  logic mask_queue_empty;
  assign mask_queue_empty = (mask_queue_cnt_q == '0);

  always_ff @(posedge clk_i or negedge rst_ni) begin: p_mask_queue_ff
    if (!rst_ni) begin
      mask_queue_q           <= '0;
      mask_queue_valid_q     <= '0;
      mask_queue_write_pnt_q <= '0;
      mask_queue_read_pnt_q  <= '0;
      mask_queue_cnt_q       <= '0;
    end else begin
      mask_queue_q           <= mask_queue_d;
      mask_queue_valid_q     <= mask_queue_valid_d;
      mask_queue_write_pnt_q <= mask_queue_write_pnt_d;
      mask_queue_read_pnt_q  <= mask_queue_read_pnt_d;
      mask_queue_cnt_q       <= mask_queue_cnt_d;
    end
  end

  /////////////////////
  //  Result queues  //
  /////////////////////

  localparam int unsigned ResultQueueDepth = 2;

  // There is a result queue per lane, holding the results that were not
  // yet accepted by the corresponding lane.
  typedef struct packed {
    vid_t id;
    vaddr_t addr;
    elen_t wdata;
    strb_t be;
  } payload_t;

  // Result queue
  payload_t [ResultQueueDepth-1:0][NrLanes-1:0] result_queue_d, result_queue_q;
  logic     [ResultQueueDepth-1:0][NrLanes-1:0] result_queue_valid_d, result_queue_valid_q;
  // We need two pointers in the result queue. One pointer to
  // indicate with `payload_t` we are currently writing into (write_pnt),
  // and one pointer to indicate which `payload_t` we are currently
  // reading from and writing into the lanes (read_pnt).
  logic     [idx_width(ResultQueueDepth)-1:0]   result_queue_write_pnt_d, result_queue_write_pnt_q;
  logic     [idx_width(ResultQueueDepth)-1:0]   result_queue_read_pnt_d, result_queue_read_pnt_q, result_queue_read_pnt_m;
  // We need to count how many valid elements are there in this result queue.
  logic     [idx_width(ResultQueueDepth):0]     result_queue_cnt_d, result_queue_cnt_q;
  // Vector to register the final grants from the operand requesters, which indicate
  // that the result was actually written in the VRF (while the normal grant just says
  // that the result was accepted by the operand requester stage
  logic     [NrLanes-1:0]                       result_final_gnt_d, result_final_gnt_q;

  // Is the result queue full?
  logic result_queue_full;
  assign result_queue_full = (result_queue_cnt_q == ResultQueueDepth);
  // Is the result queue empty?
  logic result_queue_empty;
  assign result_queue_empty = (result_queue_cnt_q == '0);

  iota_carry_t iota_tx_d;
  logic iota_tx_valid_d;
  logic [NrLanes-1:0] iota_write_pending_d, iota_write_pending_q;

  // vmsbf, vmsif, vmsof, vid, vcpop, vfirst variables
  logic  [NrLanes*DataWidth-1:0] alu_operand_a, alu_operand_a_seq, alu_operand_a_seq_f;
  logic  [NrLanes*DataWidth-1:0] alu_operand_b, alu_operand_b_seq;
  logic  [NrLanes*DataWidth-1:0] alu_result_vm, alu_result_vm_m, alu_result_vm_seq;
  logic  [NrLanes*DataWidth-1:0] alu_src_idx, alu_src_idx_m;
  logic  [(8+$clog2(NrLanes))-1:0] iteration_count_d, iteration_count_q;

  // Variables used to set bit for vmxor when calculating vmsof
//  id_cluster_t target_cluster;                  // in which cluster the bit needs to be set
//  logic  [$clog(NrLanes)-1:0]  target_lane;     // in which lane the bit needs to be set
//  elen_t [$clog2(NrLanes)-1:0] target_bit;      // the bit position inside the target cluster

  always_ff @(posedge clk_i or negedge rst_ni) begin: p_result_queue_ff
    if (!rst_ni) begin
      result_queue_q           <= '0;
      result_queue_valid_q     <= '0;
      result_queue_write_pnt_q <= '0;
      result_queue_read_pnt_q  <= '0;
      result_queue_read_pnt_m  <= '0;
      result_queue_cnt_q       <= '0;
      iteration_count_q        <= '0;
    end else begin
      result_queue_q           <= result_queue_d;
      result_queue_valid_q     <= result_queue_valid_d;
      result_queue_write_pnt_q <= result_queue_write_pnt_d;
      result_queue_read_pnt_m  <= result_queue_write_pnt_q;
      result_queue_read_pnt_q  <= (vinsn_issue.op == VID) ? result_queue_read_pnt_m : result_queue_read_pnt_d;
      result_queue_cnt_q       <= result_queue_cnt_d;
      iteration_count_q        <= iteration_count_d;
    end
  end

  // iteration count for masked instrctions
  always_comb begin
    // Advance the count only after both the source and mask have arrived.
    if (vinsn_issue_valid && &masku_operand_a_valid_i &&
        (!(vinsn_issue.op inside {[VCPOP:VFIRST]}) || vinsn_issue.vm || &masku_operand_m_valid_i)) begin
      iteration_count_d = iteration_count_q + 1'b1;
    end else begin
      iteration_count_d = iteration_count_q;
    end
    if (pe_req_ready_o && !vinsn_issue_valid) begin
      iteration_count_d = '0;
    end
  end

  ////////////////////////////
  //// Scalar result reg  ////
  ////////////////////////////

  elen_t result_scalar_d;
  logic  result_scalar_valid_d;

  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      result_scalar_o       <= '0;
      result_scalar_valid_o <= '0;
    end else begin
      result_scalar_o       <= result_scalar_d;
      result_scalar_valid_o <= result_scalar_valid_d;
    end
  end

  ////////////////
  //  Mask ALU  //
  ////////////////

  elen_t [NrLanes-1:0]                   alu_result;
  logic  [NrLanes*ELEN-1:0]              bit_enable;
  logic  [NrLanes*ELEN-1:0]              bit_enable_shuffle;
  logic  [NrLanes*ELEN-1:0]              bit_enable_mask;
  rvv_pkg::vew_e                         bit_enable_shuffle_eew;
  logic  [NrLanes*ELEN-1:0]              mask;
  logic  [NrLanes*ELEN-1:0]              vcpop_operand;
  logic  [NrLanes*ELEN-1:0]              vl_mask;
  logic  [$clog2(VcpopParallelism):0]    popcount;
  logic  [$clog2(VLEN):0]                popcount_d, popcount_q;
  logic  [$clog2(VfirstParallelism)-1:0] vfirst_count;
  vlen_cluster_t                       vfirst_count_d, vfirst_count_q;
  logic                                  vfirst_empty;

  // Pointers
  //
  // We need a pointer to which bit on the full VRF word we are reading mask operands from.
  logic [idx_width(DataWidth*NrLanes):0] mask_pnt_d, mask_pnt_q;
  // We need a pointer to which bit on the full VRF word we are writing results to.
  logic [idx_width(DataWidth*NrLanes):0] vrf_pnt_d, vrf_pnt_q;

  // Remaining elements of the current instruction in the read operand phase
  vlen_t read_cnt_d, read_cnt_q;
  // Remaining elements of the current instruction in the issue phase
  vlen_t issue_cnt_d, issue_cnt_q;
  // Remaining elements of the current instruction in the commit phase
  vlen_t commit_cnt_d, commit_cnt_q;

  localparam int unsigned MIN_MASKU_ALU_WIDTH = 1; // VrgatherParallelism

  localparam int unsigned IN_READY_CNT_WIDTH = idx_width(NrLanes * DataWidth / MIN_MASKU_ALU_WIDTH);
  typedef logic [IN_READY_CNT_WIDTH-1:0] in_ready_cnt_t;
  logic in_ready_cnt_en, in_ready_cnt_clr;
  in_ready_cnt_t in_ready_cnt_delta_q, in_ready_cnt_q;
  in_ready_cnt_t in_ready_threshold_d, in_ready_threshold_q;

  // assign operand slices to be processed by popcount and lzc
  assign vcpop_slice  = vcpop_operand[(iteration_count_q[idx_width(N_SLICES_CPOP)-1:0] * VcpopParallelism) +: VcpopParallelism];
  assign vfirst_slice = vcpop_operand[(iteration_count_q[idx_width(N_SLICES_VFIRST)-1:0] * VfirstParallelism) +: VfirstParallelism];

  assign in_ready_cnt_delta_q = 1;

  // Counter to trigger the input ready.
  // Ready triggered when all the slices of the VRF word have been consumed.
  delta_counter #(
    .WIDTH(IN_READY_CNT_WIDTH)
  ) i_in_ready_cnt (
    .clk_i,
    .rst_ni,
    .clear_i(in_ready_cnt_clr    ),
    .en_i   (in_ready_cnt_en     ),
    .load_i (1'b0                ),
    .down_i (1'b0                ),
    .delta_i(in_ready_cnt_delta_q),
    .d_i    ('0                  ),
    .q_o    (in_ready_cnt_q      ),
    .overflow_o(/* Unused */)
  );

  // Population count for vcpop.m instruction
  popcount #(
    .INPUT_WIDTH (VcpopParallelism)
  ) i_popcount (
    .data_i    (vcpop_slice  ),
    .popcount_o(popcount     )
  );

  // Trailing zero counter
  lzc #(
    .WIDTH(VfirstParallelism),
    .MODE (0)
  ) i_clz (
    .in_i    (vfirst_slice),
    .cnt_o   (vfirst_count ),
    .empty_o (vfirst_empty )
  );

  logic [NrLanes-1:0] masku_operand_valid;


  always_comb begin: p_mask_alu
    alu_result          = '0;
    bit_enable          = '0;
    bit_enable_shuffle  = '0;
    bit_enable_mask     = '0;
    alu_result_vm       = '0;
    alu_result_vm_m     = '0;
    alu_result_vm_seq   = '0;
    alu_operand_b_seq   = '0;
    mask                = '0;
    vcpop_operand       = '0;
    vl_mask             = '0;
    masku_operand_ready = '0;
    in_ready_threshold_d   = in_ready_threshold_q;
    in_ready_cnt_clr    = '0;

    // Comparisons work on vtype.vsew from VALU or VMFPU
    bit_enable_shuffle_eew = vinsn_issue.op inside {[VMFEQ:VMSGTU], [VMSGT:VMSBC]}
                           ? vinsn_issue.vtype.vsew
                           : vinsn_issue.eew_vd_op;

    if (vinsn_issue_valid) begin
      // Calculate bit enable
      // The result can be taken either from the result of an operation (mask_operand_a_i), or
      // from the previous value of the destination register (mask_operand_b_i). Byte strobes
      // do not work here, since this has to be done at a bit granularity. Therefore, the Mask Unit
      // received both operands, and does a masking depending on the value of the vl.
      
      `ifndef USE_EEW1
        if (vinsn_issue.vl >= ELEN*NrLanes)
          bit_enable = '1;
        else begin
          if (pe_req_i.op inside{[VCPOP:VFIRST]}) begin
            bit_enable[vinsn_issue.vl_org] = 1'b1;
            bit_enable                 = bit_enable - 1;
          end else begin
            bit_enable[vinsn_issue.vl] = 1'b1;
            bit_enable                 = bit_enable - 1;
          end
        end

        // Shuffle the bit enable signal
        for (int b = 0; b < NrLanes*StrbWidth; b++) begin
          automatic int vrf_byte              = shuffle_index(b, NrLanes, EW8);
          bit_enable_shuffle[8*vrf_byte +: 8] = bit_enable[8*b +: 8];

          // Take the mask into account
          if (!vinsn_issue.vm) begin
            automatic int mask_byte          = shuffle_index(b, NrLanes, vinsn_issue.eew_vmask);
            automatic int mask_byte_lane     = mask_byte[idx_width(StrbWidth) +: idx_width(NrLanes)];
            automatic int mask_byte_offset   = mask_byte[idx_width(StrbWidth)-1:0];
            bit_enable_mask[8*vrf_byte +: 8] = bit_enable_shuffle[8*vrf_byte +: 8] &
              masku_operand_m_i[mask_byte_lane][8*mask_byte_offset +: 8];
          end else begin
            bit_enable_mask[8*vrf_byte +: 8] = bit_enable_shuffle[8*vrf_byte +: 8];
          end
        end
      `else
        if (vinsn_issue.vl >= ELEN*NrLanes)
          bit_enable = '1;
        else begin
          // Generate enable mask corresponding to EW=1 format
          for (int lane=0; lane < NrLanes; lane++) begin
            automatic int nelements = vinsn_issue.vl >> $clog2(NrLanes);
            automatic logic[DataWidth-1:0] bit_enable_lane = '0; 
            if (lane < vinsn_issue.vl[$clog2(NrLanes)-1:0]) begin
              nelements += 1;
            end
            bit_enable_lane[nelements] = 1'b1;
            bit_enable_lane = bit_enable_lane - 1;
            if (!vinsn_issue.vm) begin
              bit_enable_lane = bit_enable_lane & masku_operand_m_i[lane];
            end
            bit_enable[lane*DataWidth +: DataWidth] = bit_enable_lane;
          end
        end
        bit_enable_mask = bit_enable;
        bit_enable_shuffle = bit_enable;
      `endif

      alu_operand_a = masku_operand_a_i;
      alu_operand_b = masku_operand_b_i;

      // Only ready when all slices are computed
      if (|masku_operand_a_valid_i) begin
        in_ready_cnt_en = 1'b1;
        // Scalar mask operations hold each word until its final slice or tail.
        if (vinsn_issue.op inside {[VCPOP:VFIRST]}) begin
          masku_operand_ready = iteration_count_q % N_SLICES_CPOP == N_SLICES_CPOP - 1 ||
              issue_cnt_q <= VcpopParallelism;
        end
      end else begin
        in_ready_cnt_en = 1'b0;
      end


      // Deshuffle the operands for the mask instructions
      for (int b = 0; b < (NrLanes*StrbWidth); b++) begin
        automatic int deshuffle_byte;
        if (!(vinsn_issue.op inside{[VCPOP:VFIRST]})) begin
          deshuffle_byte             = deshuffle_index(b, NrLanes, EW8);
        end else begin
          deshuffle_byte             = deshuffle_index(b, NrLanes, vinsn_issue.vtype.vsew);
        end
        alu_operand_b_seq[8*deshuffle_byte +: 8] = alu_operand_a[8*b +: 8];
      end

      // Mask generation
      unique case (vinsn_issue.op) inside
        VID:
          if (&masku_operand_a_valid_i) begin
            unique case (vinsn_issue.vtype.vsew)
              EW8 : for (int i = 0; i < (DataWidth * NrLanes)/8; i++)
                      mask [(i*8) +: 8]   = {8{bit_enable_mask [i+(((DataWidth * NrLanes)/8)*(iteration_count_d-1))]}};
              EW16: for (int i = 0; i < (DataWidth * NrLanes)/16; i++)
                      mask [(i*16) +: 16] = {16{bit_enable_mask [i+(((DataWidth * NrLanes)/16)*(iteration_count_d-1))]}};
              EW32: for (int i = 0; i < (DataWidth * NrLanes)/32; i++)
                      mask [(i*32) +: 32] = {32{bit_enable_mask [i+(((DataWidth * NrLanes)/32)*(iteration_count_d-1))]}};
              EW64: for (int i = 0; i < (DataWidth * NrLanes)/64; i++)
                      mask [(i*64) +: 64] = {64{bit_enable_mask [i+(((DataWidth * NrLanes)/64)*(iteration_count_d-1))]}};
            endcase
          end else begin
            mask = '0;
          end
        default:;
      endcase

      // Evaluate the instruction
      unique case (vinsn_issue.op) inside
        [VMSBF:VMSIF]: begin
          // The dispatcher supplies the global first-hit index. Generate the
          // packed prefix directly, preserving disabled and tail bits from vd.
          for (int bit_index = 0; bit_index < NrLanes*DataWidth; bit_index++) begin
            automatic int local_bit = int'(vinsn_issue.vl - issue_cnt_q) + bit_index;
            automatic int global_bit = ((local_bit / NrLanes) << num_clusters_i) * NrLanes +
                int'(cluster_id_i) * NrLanes + local_bit % NrLanes;
            automatic int physical_bit = 8*shuffle_index(bit_index/8, NrLanes, EW8) + bit_index%8;
            automatic int lane = physical_bit / DataWidth;
            automatic int offset = physical_bit % DataWidth;
            alu_result[lane][offset] = masku_operand_b_i[lane][offset];
            if (local_bit < vinsn_issue.vl &&
                (vinsn_issue.vm || masku_operand_m_i[lane][offset]))
              case (vinsn_issue.op)
                VMSBF: alu_result[lane][offset] = elen_t'(global_bit) < vinsn_issue.scalar_op;
                VMSOF: alu_result[lane][offset] = elen_t'(global_bit) == vinsn_issue.scalar_op;
                default: alu_result[lane][offset] = elen_t'(global_bit) <= vinsn_issue.scalar_op;
              endcase
          end
        end
        [VMANDNOT:VMXNOR]: begin
          automatic int target_cluster = (vinsn_issue.vl_cluster & cluster_round_mask) >> $clog2(NrLanes); // in which cluster the bit needs to be set
          automatic int target_lane    = (vinsn_issue.vl/(NrLanes*8))/8;                                                                    // in which lane the bit needs to be set
          automatic int target_bit = (NrLanes * (vinsn_issue.vl_cluster >> ($clog2(NrLanes) + num_clusters_i)) +
                                      (vinsn_issue.vl_cluster % NrLanes)) - 1; // the bit position inside the target cluster

          alu_result = (masku_operand_a_i & bit_enable_mask) | (masku_operand_b_i & ~bit_enable_mask);

          if (vinsn_issue.is_vmsof) begin
            if (cluster_id_i == target_cluster) begin
              if ((target_bit >> $clog2(ELEN)) == iteration_count_q) begin
                alu_result[target_lane][target_bit] = 1'b1;
              end
            end
          end
        end
        [VMFEQ:VMSGTU], [VMSGT:VMSBC] : begin
          automatic logic [ELEN*NrLanes-1:0] alu_result_flat = '0;

          unique case (vinsn_issue.vtype.vsew)
            EW8: for (int b = 0; b < 8*NrLanes; b++) begin
                `ifndef USE_EEW1
                  // Shuffle the source byte, then find the lane and the offset of this byte in the
                  // full operand word.
                  automatic int src_byte        = shuffle_index(1*b, NrLanes, EW8);
                  automatic int src_byte_lane   = src_byte[idx_width(StrbWidth) +: idx_width(NrLanes)];
                  automatic int src_byte_offset = src_byte[idx_width(StrbWidth)-1:0];

                  // Find the destination byte
                  automatic int dest_bit_seq  = b + vrf_pnt_q;
                  automatic int dest_byte_seq = dest_bit_seq / StrbWidth;
                  automatic int dest_byte     = shuffle_index(dest_byte_seq, NrLanes, EW8);
                  automatic int dest_byte_lane   = dest_byte[idx_width(StrbWidth) +: idx_width(NrLanes)];
                  automatic int dest_byte_offset = dest_byte[idx_width(StrbWidth)-1:0];

                  alu_result_flat[StrbWidth*dest_byte + dest_bit_seq[idx_width(StrbWidth)-1:0]] =
                  (!vinsn_issue.vm && !masku_operand_a_i[src_byte_lane][8*src_byte_offset+1]) ?
                  masku_operand_b_i[dest_byte_lane][8*dest_byte_offset + dest_bit_seq[idx_width(StrbWidth)-1:0]] :
                  masku_operand_a_i[src_byte_lane][8*src_byte_offset];
                `else
                  automatic int src_byte        = shuffle_index(1*b, NrLanes, EW8);
                  automatic int src_byte_lane   = src_byte[idx_width(StrbWidth) +: idx_width(NrLanes)];
                  automatic int src_byte_offset = src_byte[idx_width(StrbWidth)-1:0];
                  automatic int dst_bit_seq_lane = src_byte_offset[idx_width(StrbWidth)-1:0]  + (vrf_pnt_q >> $clog2(NrLanes));
                  
                  alu_result_flat[src_byte_lane*DataWidth + dst_bit_seq_lane] = 
                    (!vinsn_issue.vm && !masku_operand_a_i[src_byte_lane][8*src_byte_offset+1]) ?
                    masku_operand_b_i[src_byte_lane][8*src_byte_offset] :
                    masku_operand_a_i[src_byte_lane][8*src_byte_offset];
                `endif
              end
            EW16: for (int b = 0; b < 4*NrLanes; b++) begin
                `ifndef USE_EEW1
                  // Shuffle the source byte, then find the lane and the offset of this byte in the
                  // full operand word.
                  automatic int src_byte        = shuffle_index(2*b, NrLanes, EW16);
                  automatic int src_byte_lane   = src_byte[idx_width(StrbWidth) +: idx_width(NrLanes)];
                  automatic int src_byte_offset = src_byte[idx_width(StrbWidth)-1:0];

                  // Find the destination byte
                  automatic int dest_bit_seq  = b + vrf_pnt_q;
                  automatic int dest_byte_seq = dest_bit_seq / StrbWidth;
                  automatic int dest_byte     = shuffle_index(dest_byte_seq, NrLanes, EW8);
                  automatic int dest_byte_lane   = dest_byte[idx_width(StrbWidth) +: idx_width(NrLanes)];
                  automatic int dest_byte_offset = dest_byte[idx_width(StrbWidth)-1:0];

                  alu_result_flat[StrbWidth*dest_byte + dest_bit_seq[idx_width(StrbWidth)-1:0]] =
                  (!vinsn_issue.vm && !masku_operand_a_i[src_byte_lane][8*src_byte_offset+1]) ?
                  masku_operand_b_i[dest_byte_lane][8*dest_byte_offset + dest_bit_seq[idx_width(StrbWidth)-1:0]] :
                  masku_operand_a_i[src_byte_lane][8*src_byte_offset];
                `else
                  automatic int src_byte        = shuffle_index(2*b, NrLanes, EW16);
                  automatic int src_byte_lane   = src_byte[idx_width(StrbWidth) +: idx_width(NrLanes)];
                  automatic int src_byte_offset = src_byte[idx_width(StrbWidth)-1:0];
                  automatic int dst_bit_seq_lane = src_byte_offset[idx_width(StrbWidth)-1:idx_width(StrbWidth)-2]  + (vrf_pnt_q >> $clog2(NrLanes));
                  
                  alu_result_flat[src_byte_lane*DataWidth + dst_bit_seq_lane] = 
                    (!vinsn_issue.vm && !masku_operand_a_i[src_byte_lane][8*src_byte_offset+1]) ?
                    masku_operand_b_i[src_byte_lane][8*src_byte_offset] :
                    masku_operand_a_i[src_byte_lane][8*src_byte_offset];
                `endif
              end
            EW32: for (int b = 0; b < 2*NrLanes; b++) begin
                `ifndef USE_EEW1
                  // Shuffle the source byte, then find the lane and the offset of this byte in the
                  // full operand word.
                  automatic int src_byte        = shuffle_index(4*b, NrLanes, EW32);
                  automatic int src_byte_lane   = src_byte[idx_width(StrbWidth) +: idx_width(NrLanes)];
                  automatic int src_byte_offset = src_byte[idx_width(StrbWidth)-1:0];

                  // Find the destination byte
                  automatic int dest_bit_seq  = b + vrf_pnt_q;
                  automatic int dest_byte_seq = dest_bit_seq / StrbWidth;
                  automatic int dest_byte     = shuffle_index(dest_byte_seq, NrLanes, EW8);
                  automatic int dest_byte_lane   = dest_byte[idx_width(StrbWidth) +: idx_width(NrLanes)];
                  automatic int dest_byte_offset = dest_byte[idx_width(StrbWidth)-1:0];

                  alu_result_flat[StrbWidth*dest_byte + dest_bit_seq[idx_width(StrbWidth)-1:0]] =
                  (!vinsn_issue.vm && !masku_operand_a_i[src_byte_lane][8*src_byte_offset+1]) ?
                  masku_operand_b_i[dest_byte_lane][8*dest_byte_offset + dest_bit_seq[idx_width(StrbWidth)-1:0]] :
                  masku_operand_a_i[src_byte_lane][8*src_byte_offset];
                `else
                  automatic int src_byte        = shuffle_index(4*b, NrLanes, EW32);
                  automatic int src_byte_lane   = src_byte[idx_width(StrbWidth) +: idx_width(NrLanes)];
                  automatic int src_byte_offset = src_byte[idx_width(StrbWidth)-1:0];
                  automatic int dst_bit_seq_lane = src_byte_offset[idx_width(StrbWidth)-1] + (vrf_pnt_q >> $clog2(NrLanes));
                  
                  alu_result_flat[src_byte_lane*DataWidth + dst_bit_seq_lane] = 
                    (!vinsn_issue.vm && !masku_operand_a_i[src_byte_lane][8*src_byte_offset+1]) ?
                    masku_operand_b_i[src_byte_lane][8*src_byte_offset] :
                    masku_operand_a_i[src_byte_lane][8*src_byte_offset];
                `endif
              end
            EW64: for (int b = 0; b < 1*NrLanes; b++) begin
              `ifndef USE_EEW1
                // Shuffle the source byte, then find the lane and the offset of this byte in the
                // full operand word.
                automatic int src_byte        = shuffle_index(8*b, NrLanes, EW64);
                automatic int src_byte_lane   = src_byte[idx_width(StrbWidth) +: idx_width(NrLanes)];
                automatic int src_byte_offset = src_byte[idx_width(StrbWidth)-1:0];

                // Find the destination byte
                automatic int dest_bit_seq  = b + vrf_pnt_q;
                automatic int dest_byte_seq = dest_bit_seq / StrbWidth;
                automatic int dest_byte     = shuffle_index(dest_byte_seq, NrLanes, EW8);
                automatic int dest_byte_lane   = dest_byte[idx_width(StrbWidth) +: idx_width(NrLanes)];
                automatic int dest_byte_offset = dest_byte[idx_width(StrbWidth)-1:0];

                alu_result_flat[StrbWidth*dest_byte + dest_bit_seq[idx_width(StrbWidth)-1:0]] =
                  (!vinsn_issue.vm && !masku_operand_a_i[src_byte_lane][8*src_byte_offset+1]) ?
                  masku_operand_b_i[dest_byte_lane][8*dest_byte_offset + dest_bit_seq[idx_width(StrbWidth)-1:0]] :
                  masku_operand_a_i[src_byte_lane][8*src_byte_offset];
              `else
                automatic int src_byte        = shuffle_index(8*b, NrLanes, EW64);
                automatic int src_byte_lane   = src_byte[idx_width(StrbWidth) +: idx_width(NrLanes)];
                automatic int src_byte_offset = src_byte[idx_width(StrbWidth)-1:0];
                automatic int dst_bit_seq_lane = vrf_pnt_q >> $clog2(NrLanes);
                
                alu_result_flat[src_byte_lane*DataWidth + dst_bit_seq_lane] = 
                  (!vinsn_issue.vm && !masku_operand_a_i[src_byte_lane][8*src_byte_offset+1]) ?
                  masku_operand_b_i[src_byte_lane][8*src_byte_offset] :
                  masku_operand_a_i[src_byte_lane][8*src_byte_offset];
              `endif
              end
            default:;
          endcase

          // Final assignment
          alu_result = (alu_result_flat & bit_enable_shuffle) |
            (masku_operand_b_i & ~bit_enable_shuffle);
            
        end
        VID: begin
          if (&masku_operand_a_valid_i) begin
            unique case (vinsn_issue.vtype.vsew)
              EW8 : begin
                for (int index = 1; index < (NrLanes*DataWidth)/8; index++) begin
                  alu_result_vm [(index*8) +: 7] = (((NrLanes * DataWidth)/8) >= vinsn_issue.vl) ? index : index-(((vinsn_issue.vl/((NrLanes * DataWidth)/8))-iteration_count_d)*32);
                  alu_result_vm_m = alu_result_vm & mask;
                end
              end
              EW16: begin
                for (int index = 1; index < (NrLanes*DataWidth)/16; index++) begin
                  alu_result_vm [(index*16) +: 15] = (((NrLanes * DataWidth)/8) >= vinsn_issue.vl) ? index : index-(((vinsn_issue.vl/((NrLanes * DataWidth)/8))-iteration_count_d)*16);
                  alu_result_vm_m = alu_result_vm & mask;
                end
              end
              EW32: begin
                for (int index = 1; index < (NrLanes*DataWidth)/32; index++) begin
                  alu_result_vm [(index*32) +: 31] = (((NrLanes * DataWidth)/8) >= vinsn_issue.vl) ? index : index-(((vinsn_issue.vl/((NrLanes * DataWidth)/8))-iteration_count_d)*8);
                  alu_result_vm_m = alu_result_vm & mask;
                end
              end
              EW64: begin
                for (int index = 1; index < (NrLanes*DataWidth)/64; index++) begin
                  alu_result_vm [(index*64) +: 63] = (((NrLanes * DataWidth)/8) >= vinsn_issue.vl) ? index : index-(((vinsn_issue.vl/((NrLanes * DataWidth)/8))-iteration_count_d)*4);
                  alu_result_vm_m = alu_result_vm & mask;
                end
              end
            endcase
          end
        end
        // Put source and mask bytes in the same order before counting their bits.
        [VCPOP:VFIRST]: begin
          for (int b = 0; b < NrLanes*StrbWidth; b++) begin
            automatic int mask_byte = shuffle_index(b, NrLanes, vinsn_issue.eew_vmask);
            vcpop_operand[8*b +: 8] = alu_operand_b_seq[8*b +: 8] &
                (vinsn_issue.vm ? 8'hff : masku_operand_m_i[mask_byte / StrbWidth][8*(mask_byte % StrbWidth) +: 8]);
          end
          // Exclude bits beyond VL in every word, including the final partial word.
          for (int i = 0; i < NrLanes*ELEN; i++)
            vl_mask[i] = (iteration_count_q / N_SLICES_CPOP) * NrLanes * ELEN + i < vinsn_issue.vl_org;
          vcpop_operand &= vl_mask;
        end
        default: begin
          alu_result    = '0;
          alu_result_vm = '0;
        end
      endcase
    end else begin
      in_ready_cnt_en = 1'b0;
      in_ready_cnt_clr = 1'b1;
    end

    // Only needed for vcpop and vfirst to ensure that all slices are calculated
    // Buffered operands belong to the issued instruction, even if the next request changes.
    if (!(vinsn_issue.op inside{[VCPOP:VFIRST]})) begin
      masku_operand_ready = 1'b1;
    end

    // Shuffle result for masked instructions
    for (int b = 0; b < (NrLanes*StrbWidth); b++) begin
      automatic int shuffle_byte             = shuffle_index(b, NrLanes, vinsn_issue.vtype.vsew);
      alu_result_vm_seq[8*shuffle_byte +: 8] = alu_result_vm_m[8*b +: 8];
    end

    // alu_result propagation mux
    if (vinsn_issue.op == VID)
      alu_result = alu_result_vm_seq;

  end: p_mask_alu

  /////////////////
  //  Mask unit  //
  /////////////////

  // Vector instructions currently running
  logic [NrVInsn-1:0] vinsn_running_d, vinsn_running_q;

  // Interface with the main sequencer
  pe_resp_t pe_resp;

  // Effective MASKU stride in case of VSLIDEUP
  // MASKU receives chunks of 64 * NrLanes mask bits from the lanes
  // VSLIDEUP only needs the bits whose index >= than its stride
  // So, the operand requester does not send vl mask bits to MASKU
  // and trims all the unused 64 * NrLanes mask bits chunks
  // Therefore, the stride needs to be trimmed, too
  elen_t trimmed_stride;

  logic [NrLanes-1:0] fake_a_valid;
  logic last_incoming_a;
  logic unbalanced_a;
  vlen_t remaining_a;

  // Information about which is the target FU of the request
  assign masku_operand_fu = (vinsn_issue.op inside {[VMFEQ:VMFGE]}) ? MaskFUMFpu : MaskFUAlu;

  // Compute the next lane group without consuming its data or carry. The issue
  // stage below advances all three only when the result queue can retain the group.
  int unsigned iota_global_base;
  logic iota_needs_carry, iota_last_mask_group, iota_last_result_group;
  vlen_cluster_t iota_count_out;
  payload_t [NrLanes-1:0] iota_result_word;
  always_comb begin : p_iota_group
    automatic int local_base = int'(vinsn_issue.vl) - int'(issue_cnt_q);
    automatic int group = local_base / NrLanes;
    automatic int packed_bit_base = local_base % (NrLanes * DataWidth);
    automatic int word_shift = int'(EW64) - int'(vinsn_issue.vtype.vsew);
    automatic int group_in_word = group & ((1 << word_shift) - 1);
    automatic int bytes_per_element = 1 << vinsn_issue.vtype.vsew;
    iota_global_base = ((group << num_clusters_i) + int'(cluster_id_i)) * NrLanes;
    iota_needs_carry = num_clusters_i != 0 && iota_global_base != 0;
    iota_last_mask_group = packed_bit_base + NrLanes == NrLanes * DataWidth;
    iota_last_result_group = group_in_word == (1 << word_shift) - 1;
    iota_result_word = result_queue_q[result_queue_write_pnt_q];
    iota_count_out = iota_needs_carry ? iota_rx_i : iota_tx_o.count;
    for (int lane = 0; lane < NrLanes; lane++) begin
      // The source is packed EW8; the result follows the destination SEW layout.
      automatic int bit_index = packed_bit_base + lane;
      automatic int physical_bit = 8*shuffle_index(bit_index/8, NrLanes, EW8) + bit_index%8;
      automatic int source_lane = physical_bit / DataWidth;
      automatic int source_bit = physical_bit % DataWidth;
      automatic int element_in_word = group_in_word*NrLanes + lane;
      automatic int result_byte = shuffle_index(element_in_word << vinsn_issue.vtype.vsew,
        NrLanes, vinsn_issue.vtype.vsew);
      automatic int result_lane = result_byte / StrbWidth;
      automatic int byte_offset = result_byte % StrbWidth;
      iota_result_word[result_lane].id = vinsn_issue.id;
      iota_result_word[result_lane].addr =
        vaddr(vinsn_issue.vd, NrLanes) + vaddr_t'(group >> word_shift);
      if (lane < issue_cnt_q && (vinsn_issue.vm || masku_operand_m_i[source_lane][source_bit])) begin
        for (int b = 0; b < StrbWidth; b++) begin
          if (b >= byte_offset && b < byte_offset + bytes_per_element) begin
            iota_result_word[result_lane].wdata[8*b +: 8] =
              8'(elen_t'(iota_count_out) >> (8*(b - byte_offset)));
            iota_result_word[result_lane].be[b] = 1'b1;
          end
        end
        iota_count_out += vlen_cluster_t'(masku_operand_b_i[source_lane][source_bit]);
      end
    end
  end

  // The scoreboard retires an iota result word by elements, while packed mask
  // results account for the full bit capacity of the word.
  int unsigned committed_elements;
  assign committed_elements = vinsn_commit.op == VIOTA ?
    NrLanes * (ELENB >> vinsn_commit.vtype.vsew) : NrLanes * DataWidth;

  assign pe_req_ready_o = !vinsn_queue_full;

  //////////////////////////////////
  //  Write results into the VRF  //
  //////////////////////////////////
  for (genvar lane = 0; lane < NrLanes; lane++) begin : gen_result_ports
    assign masku_result_req_o[lane]   = result_queue_valid_q[result_queue_read_pnt_q][lane];
    assign masku_result_addr_o[lane]  = result_queue_q[result_queue_read_pnt_q][lane].addr;
    assign masku_result_id_o[lane]    = result_queue_q[result_queue_read_pnt_q][lane].id;
    assign masku_result_wdata_o[lane] = result_queue_q[result_queue_read_pnt_q][lane].wdata;
    assign masku_result_be_o[lane]    = result_queue_q[result_queue_read_pnt_q][lane].be;
  end

  always_comb begin: p_masku
    // Maintain state
    vinsn_queue_d  = vinsn_queue_q;
    read_cnt_d     = read_cnt_q;
    issue_cnt_d    = issue_cnt_q;
    commit_cnt_d   = commit_cnt_q;

    mask_pnt_d     = mask_pnt_q;
    vrf_pnt_d      = vrf_pnt_q;

    popcount_d     = popcount_q;
    vfirst_count_d = vfirst_count_q;

    mask_queue_d           = mask_queue_q;
    mask_queue_valid_d     = mask_queue_valid_q;
    mask_queue_write_pnt_d = mask_queue_write_pnt_q;
    mask_queue_read_pnt_d  = mask_queue_read_pnt_q;
    mask_queue_cnt_d       = mask_queue_cnt_q;

    result_queue_d           = result_queue_q;
    result_queue_valid_d     = result_queue_valid_q;
    result_queue_write_pnt_d = result_queue_write_pnt_q;
    result_queue_read_pnt_d  = result_queue_read_pnt_q;
    result_queue_cnt_d       = result_queue_cnt_q;

    result_final_gnt_d = result_final_gnt_q;
    iota_tx_d = iota_tx_o;
    iota_tx_valid_d = iota_tx_valid_o && !iota_tx_ready_i;
    iota_rx_ready_o = 1'b0;
    iota_write_pending_d = iota_write_pending_q & ~masku_result_final_gnt_i;

    trimmed_stride = pe_req_i.stride;

    // Vector instructions currently running
    vinsn_running_d = vinsn_running_q & pe_vinsn_running_i;

    // We are not ready, by default
    pe_resp                 = '0;
    masku_operand_a_ready_o = '0;
    masku_operand_b_ready_o = '0;
    masku_operand_m_ready_o = '0;

    // scalar path signals
    result_scalar_d       = result_scalar_o;
    result_scalar_valid_d = result_scalar_valid_o;

    // Balance the incoming valid
    // issue_cnt_q tracks the elements still being accumulated in the current result word.
    // commit_cnt_q cannot be used here because masked instructions also decrement it while
    // consuming predicate-mask beats.
    remaining_a    = issue_cnt_q - vrf_pnt_q;
    unbalanced_a   = |remaining_a[idx_width(NrLanes)-1:0];
    last_incoming_a = remaining_a < NrLanes;
    fake_a_valid   = '0;
    for (int unsigned i = 1; i < NrLanes; i++)
      if (i >= {1'b0, remaining_a[idx_width(NrLanes)-1:0]})
        fake_a_valid[i] = last_incoming_a & unbalanced_a;

    /////////////////////
    //  Mask Operands  //
    /////////////////////

    // Is there an instruction ready to be issued?
    if (vinsn_issue_valid && !vd_scalar(vinsn_issue.op) && !(vinsn_issue.op inside {[VMSBF:VIOTA]})) begin
      // Is there place in the mask queue to write the mask operands?
      // Did we receive the mask bits on the MaskM channel?
      if (!vinsn_issue.vm && !mask_queue_full && &masku_operand_m_valid_i) begin
        // Copy data from the mask operands into the mask queue
        for (int vrf_seq_byte = 0; vrf_seq_byte < NrLanes*StrbWidth; vrf_seq_byte++) begin
          
        `ifndef USE_EEW1
          // Map vrf_seq_byte to the corresponding byte in the VRF word.
          automatic int vrf_byte = shuffle_index(vrf_seq_byte, NrLanes, vinsn_issue.vtype.vsew);

          // At which lane, and what is the byte offset in that lane, of the byte vrf_byte?
          // NOTE: This does not work if the number of lanes is not a power of two.
          // If that is needed, the following two lines must be changed accordingly.
          automatic int vrf_lane   = vrf_byte >> $clog2(StrbWidth);
          automatic int vrf_offset = vrf_byte[idx_width(StrbWidth)-1:0];

          // The VRF pointer can be broken into a byte offset, and a bit offset
          automatic int vrf_pnt_byte_offset = mask_pnt_q >> $clog2(StrbWidth);
          automatic int vrf_pnt_bit_offset  = mask_pnt_q[idx_width(StrbWidth)-1:0];

          // A single bit from the mask operands can be used several times, depending on the eew.
          automatic int mask_seq_bit  = vrf_seq_byte >> int'(vinsn_issue.vtype.vsew);
          automatic int mask_seq_byte = (mask_seq_bit >> $clog2(StrbWidth)) + vrf_pnt_byte_offset;
          // Shuffle this source byte
          automatic int mask_byte     = shuffle_index(mask_seq_byte, NrLanes, vinsn_issue.eew_vmask);
          // Account for the bit offset
          automatic int mask_bit = (mask_byte << $clog2(StrbWidth)) +
            mask_seq_bit[idx_width(StrbWidth)-1:0] + vrf_pnt_bit_offset;

          // At which lane, and what is the bit offset in that lane, of the mask operand from
          // mask_seq_bit?
          automatic int mask_lane   = mask_bit >> idx_width(DataWidth);
          automatic int mask_offset = mask_bit[idx_width(DataWidth)-1:0];

          // Copy the mask operand
          mask_queue_d[mask_queue_write_pnt_q][vrf_lane][vrf_offset] =
            masku_operand_m_i[mask_lane][mask_offset];
        `else
          automatic int vrf_byte   = shuffle_index(vrf_seq_byte, NrLanes, vinsn_issue.vtype.vsew);
          automatic int vrf_lane   = vrf_byte >> $clog2(StrbWidth);
          automatic int vrf_offset = vrf_byte[idx_width(StrbWidth)-1:0];
          automatic int mask_lane  = vrf_lane;
          automatic int mask_offset = mask_pnt_q >> $clog2(NrLanes);
          automatic int mask_seq_bit  = (vrf_byte[idx_width(StrbWidth)-1:0] >> int'(vinsn_issue.vtype.vsew)) + mask_offset;
          mask_queue_d[mask_queue_write_pnt_q][vrf_lane][vrf_offset] = masku_operand_m_i[mask_lane][mask_seq_bit];
        `endif

        end

        // Account for the used operands
        mask_pnt_d += NrLanes * (1 << (int'(EW64) - vinsn_issue.vtype.vsew));

        // Increment result queue pointers and counters
        mask_queue_cnt_d += 1;
        if (mask_queue_write_pnt_q == MaskQueueDepth-1)
          mask_queue_write_pnt_d = '0;
        else
          mask_queue_write_pnt_d = mask_queue_write_pnt_q + 1;

        // Account for the operands that were issued
        read_cnt_d = read_cnt_q - NrLanes * (1 << (int'(EW64) - vinsn_issue.vtype.vsew));
        if (read_cnt_q < NrLanes * (1 << (int'(EW64) - vinsn_issue.vtype.vsew)))
          read_cnt_d = '0;

        // Trigger the request signal
        mask_queue_valid_d[mask_queue_write_pnt_q] = {NrLanes{1'b1}};

        // Are there lanes with no valid elements? If so, mute their request signal.
        // Comparisons are an exception: the lane sequencer rounds every lane up to the
        // same number of micro-operations, so padded lanes must receive the final mask
        // beat as well. bit_enable masks their tail results before writeback.
        if (read_cnt_q < NrLanes &&
            !(vinsn_issue.op inside {[VMFEQ:VMSGTU], [VMSGT:VMSBC]}))
          mask_queue_valid_d[mask_queue_write_pnt_q] = (1 << read_cnt_q) - 1;

        // Consumed all valid bytes from the lane operands
        if (mask_pnt_d == NrLanes*64 || read_cnt_d == '0) begin
          // Request another beat
          masku_operand_m_ready_o = '1;
          // Reset the pointer
          mask_pnt_d              = '0;
        end
      end
    end

    //////////////////////////////
    // Calculate scalar results //
    //////////////////////////////

    // Is there an instruction ready to be issued?
    if (vinsn_issue_valid && vd_scalar(vinsn_issue.op)) begin
      // Scalar mask operations must receive every requested lane before consuming its word.
      if (&masku_operand_a_valid_i &&
          (&masku_operand_m_valid_i || vinsn_issue.vm)) begin

        masku_operand_a_ready_o = masku_operand_a_valid_i;

        // Account for the elements that were processed

        if (vinsn_issue.op inside{[VCPOP:VFIRST]}) begin
          issue_cnt_d = issue_cnt_q - VcpopParallelism;
          if (iteration_count_d >= ((vinsn_issue.vl_org) / VcpopParallelism) + |vinsn_issue.vl_org[idx_width(VcpopParallelism)-1:0])
            issue_cnt_d = '0;
        end else begin
          issue_cnt_d = issue_cnt_q - ((NrLanes*DataWidth)/(8 << vinsn_issue.vtype.vsew));
          if (iteration_count_d >= (((8 << vinsn_issue.vtype.vsew)*(vinsn_issue.vl_org))/(DataWidth*NrLanes)))
            issue_cnt_d = '0;
        end

        // Acknowledge the operands, also triggers another beat if necessary
        if (!vinsn_issue.vm) masku_operand_m_ready_o = '1;

        popcount_d     = popcount_q + popcount;

        // Translate the first participating local bit into its architectural index.
        // Drain later words after a hit so the next instruction sees no leftovers.
        if (vinsn_issue.op == VFIRST && popcount_q == 0 && !vfirst_empty) begin
          automatic int local_bit = iteration_count_q * VfirstParallelism + vfirst_count;
          vfirst_count_d = vlen_cluster_t'(((local_bit / NrLanes) << num_clusters_i) * NrLanes +
              cluster_id_i * NrLanes + local_bit % NrLanes);
        end

        // if this is the last beat, commit the result to the scalar_result queue
        if (iteration_count_d >= ((vinsn_issue.vl_org) / VcpopParallelism) + |vinsn_issue.vl_org[idx_width(VcpopParallelism)-1:0]) begin
          result_scalar_d = (vinsn_issue.op == VCPOP) ? popcount_d : popcount_d ? vfirst_count_d : {1'b0, {($bits(elen_t)-1){1'b1}}};
          result_scalar_valid_d = '1;
          
          // Decrement the commit counter by the entire number of elements,
          // since we only commit one result for everything
          commit_cnt_d = '0;
        end
      end
    end

    //////////////////////////////////
    //  Write results to the lanes  //
    //////////////////////////////////

    // Is there an instruction ready to be issued?
    if (vinsn_issue_valid && vinsn_issue.op == VIOTA) begin
      if (!result_queue_full && !iota_tx_valid_o && &masku_operand_b_valid_i &&
          (vinsn_issue.vm || &masku_operand_m_valid_i)) begin
        iota_rx_ready_o = iota_needs_carry;
        if (!iota_needs_carry || iota_rx_valid_i) begin
          result_queue_d[result_queue_write_pnt_q] = iota_result_word;
          iota_tx_d.count = iota_count_out;
          if (num_clusters_i != 0 && iota_global_base + NrLanes < int'(vinsn_issue.vl_cluster)) begin
            iota_tx_d.dst_cluster = int'(cluster_id_i) + 1 == (1 << num_clusters_i) ?
              '0 : cluster_id_i + 1'b1;
            iota_tx_valid_d = 1'b1;
          end

          if (iota_last_mask_group || issue_cnt_q <= NrLanes) begin
            masku_operand_b_ready_o = '1;
            masku_operand_m_ready_o = vinsn_issue.vm ? '0 : '1;
          end
          if (iota_last_result_group || issue_cnt_q <= NrLanes) begin
            for (int lane = 0; lane < NrLanes; lane++)
              result_queue_valid_d[result_queue_write_pnt_q][lane] = |iota_result_word[lane].be;
            result_queue_cnt_d += 1;
            result_queue_write_pnt_d = result_queue_write_pnt_q + 1'b1;
          end
          issue_cnt_d = issue_cnt_q <= NrLanes ? '0 : issue_cnt_q - vlen_t'(NrLanes);
        end
      end
    end else if (vinsn_issue_valid && !vd_scalar(vinsn_issue.op)) begin
      // This instruction executes on the Mask Unit
      if (vinsn_issue.vfu == VFU_MaskUnit) begin
        // Is there place in the result queue to write the results?
        // Did we receive the operands?
        if (!result_queue_full &&
            ((vinsn_issue.op inside {[VMSBF:VMSIF]}) || &(masku_operand_a_valid_i | fake_a_valid)) &&
            (!vinsn_issue.use_vd_op || &masku_operand_b_valid_i) &&
            (!(vinsn_issue.op inside {[VMSBF:VMSIF]}) || vinsn_issue.vm || &masku_operand_m_valid_i)) begin
          // How many elements are we committing in total?
          // Since we are committing bits instead of bytes, we carry out the following calculation
          // with ceil(vl/8) instead.
          automatic int element_cnt_all_lanes           = (ELENB * NrLanes) >> int'(EW8);
          // How many elements are remaining to be committed? Carry out the calculation with
          // ceil(issue_cnt/8).
          `ifndef USE_EEW1
            automatic int remaining_element_cnt_all_lanes = (issue_cnt_q + 7) / 8;
            remaining_element_cnt_all_lanes               = (remaining_element_cnt_all_lanes +
            (1 << int'(EW8)) - 1) >> int'(EW8);
          `else
            automatic int remaining_element_cnt_all_lanes = issue_cnt_q;
          `endif
          
          if (element_cnt_all_lanes > remaining_element_cnt_all_lanes)
            element_cnt_all_lanes = remaining_element_cnt_all_lanes;

          // Acknowledge the operands of this instruction.
          // At this stage, acknowledge only the first operand, "a", coming from the ALU/VMFpu.
          masku_operand_a_ready_o = (vinsn_issue.op inside {[VMSBF:VMSIF]}) ? '0 : masku_operand_a_valid_i;
          if ((vinsn_issue.op inside {[VMSBF:VMSIF]}) && !vinsn_issue.vm)
            masku_operand_m_ready_o = '1;

          // Store the result in the operand queue
          for (int unsigned lane = 0; lane < NrLanes; lane++) begin
            // How many elements are we committing in this lane?
            automatic int element_cnt = element_cnt_all_lanes / NrLanes;
            if (lane < element_cnt_all_lanes[idx_width(NrLanes)-1:0])
              element_cnt += 1;

            result_queue_d[result_queue_write_pnt_q][lane] = '{
              wdata: result_queue_q[result_queue_write_pnt_q][lane].wdata | alu_result[lane],
              be   : (vinsn_issue.op == VID) ? '1 : be(element_cnt, EW8),
              addr : (vinsn_issue.op == VID) ? vaddr(vinsn_issue.vd, NrLanes) + ((vinsn_issue.vl - issue_cnt_q) >> (int'(EW64) - vinsn_issue.vtype.vsew)) : vaddr(vinsn_issue.vd, NrLanes) +
                (((vinsn_issue.vl - issue_cnt_q) / NrLanes / DataWidth)),
              id : vinsn_issue.id
            };
          end

          // Increment the VRF pointer
          if (vinsn_issue.op inside {[VMFEQ:VMSGTU], [VMSGT:VMSBC]}) begin
            vrf_pnt_d = vrf_pnt_q + (NrLanes << (int'(EW64) - vinsn_issue.vtype.vsew));

            // Filled-up a word, or finished execution
            if (vrf_pnt_d == DataWidth*NrLanes || vrf_pnt_d >= issue_cnt_q) begin
              result_queue_valid_d[result_queue_write_pnt_q] = {NrLanes{1'b1}};

              // Acknowledge the rest of the operands, which are accessed bit by bit.
              masku_operand_b_ready_o = masku_operand_b_valid_i;

              // Reset VRF pointer
              vrf_pnt_d = '0;

              // Increment result queue pointers and counters
              result_queue_cnt_d += 1;
              if (result_queue_write_pnt_q == ResultQueueDepth-1)
                result_queue_write_pnt_d = '0;
              else
                result_queue_write_pnt_d = result_queue_write_pnt_q + 1;

              // Account for the results that were issued
              issue_cnt_d = issue_cnt_q - NrLanes * DataWidth;
              if (issue_cnt_q < NrLanes * DataWidth)
                issue_cnt_d = '0;
            end
          end else if (vinsn_issue.op == VID) begin
            result_queue_valid_d[result_queue_write_pnt_q] = {NrLanes{1'b1}};

            // Acknowledge the previous value of the destination vector register.
            masku_operand_b_ready_o = masku_operand_b_valid_i;

            // Increment result queue pointers and counters
            result_queue_cnt_d += 1;
            if (result_queue_write_pnt_q == ResultQueueDepth-1)
              result_queue_write_pnt_d = '0;
            else
              result_queue_write_pnt_d = result_queue_write_pnt_q + 1;

            if (result_queue_read_pnt_q == ResultQueueDepth-1)
              result_queue_read_pnt_d = '0;
            else
              result_queue_read_pnt_d = result_queue_read_pnt_m;

            // Account for the results that were issued
            issue_cnt_d = issue_cnt_q - (1 << (int'(EW64) - vinsn_issue.vtype.vsew));
            if ((vinsn_issue.vl-issue_cnt_d)*4 >= vinsn_issue.vl)
              issue_cnt_d = '0;
          end else begin
            result_queue_valid_d[result_queue_write_pnt_q] = {NrLanes{1'b1}};

            // Acknowledge the previous value of the destination vector register.
            masku_operand_b_ready_o = masku_operand_b_valid_i;

            // Increment result queue pointers and counters
            result_queue_cnt_d += 1;
            if (result_queue_write_pnt_q == ResultQueueDepth-1)
              result_queue_write_pnt_d = '0;
            else
              result_queue_write_pnt_d = result_queue_write_pnt_q + 1;

            // Account for the results that were issued
            issue_cnt_d = issue_cnt_q - NrLanes * DataWidth;
            if (issue_cnt_q < NrLanes * DataWidth)
              issue_cnt_d = '0;
          end
        end
      end
    end

    ///////////////////////////
    //// Masked Instruction ///
    ///////////////////////////
    if (vinsn_commit_valid && vinsn_commit.op == VID) begin
      if (&masku_operand_a_valid_i && (&masku_operand_m_valid_i || vinsn_issue.vm)) begin
        // if this is the last beat, commit the result to the scalar_result queue
        commit_cnt_d = commit_cnt_q - (1 << (int'(EW64) - vinsn_commit.vtype.vsew));
        if ((vinsn_commit.vl-commit_cnt_d)*4 >= vinsn_commit.vl) begin
          commit_cnt_d = '0;
        end
      end
    end

    // Finished issuing results
    if (vinsn_issue_valid && (
          ( (vinsn_issue.vm || vinsn_issue.vfu == VFU_MaskUnit) && issue_cnt_d == '0) ||
          (!(vinsn_issue.vm || vinsn_issue.vfu == VFU_MaskUnit) && read_cnt_d == '0))) begin
      // Increment vector instruction queue pointers and counters
      vinsn_queue_d.issue_cnt -= 1;
    end

    /////////////////////////////////
    //  Send operands to the VFUs  //
    /////////////////////////////////

    for (int lane = 0; lane < NrLanes; lane++) begin: send_operand
      mask_valid_o[lane] = mask_queue_valid_q[mask_queue_read_pnt_q][lane];
      mask_o[lane]       = mask_queue_q[mask_queue_read_pnt_q][lane];
      // Received a grant from the VFUs.
      // The VLDU and the VSTU acknowledge all the operands at once.
      // Only accept the acknowledgement from the lanes if the current instruction is executing there.
      // Deactivate the request, but do not bump the pointers for now.
      if ((lane_mask_ready_i[lane] && mask_valid_o[lane] && vinsn_issue.vfu inside {VFU_Alu, VFU_MFpu, VFU_MaskUnit}) ||
           vldu_mask_ready_i || vstu_mask_ready_i || sldu_mask_ready_i) begin
        mask_queue_valid_d[mask_queue_read_pnt_q][lane] = 1'b0;
        mask_queue_d[mask_queue_read_pnt_q][lane]       = '0;
      end
    end: send_operand

    // Is this operand going to the lanes?
    mask_valid_lane_o = vinsn_issue.vfu inside {VFU_Alu, VFU_MFpu, VFU_MaskUnit};

    if (vd_scalar(vinsn_issue.op)) begin
      mask_valid_o = (vinsn_issue.vm) ? '0 : '1;
    end

    // All lanes accepted the VRF request
    if (!(|mask_queue_valid_d[mask_queue_read_pnt_q]))
      // There is something waiting to be written
      if (!mask_queue_empty) begin
        // Increment the read pointer
        if (mask_queue_read_pnt_q == MaskQueueDepth-1)
          mask_queue_read_pnt_d = 0;
        else
          mask_queue_read_pnt_d = mask_queue_read_pnt_q + 1;

        // Reset the queue
        mask_queue_d[mask_queue_read_pnt_q] = '0;

        // Decrement the counter of mask operands waiting to be used
        mask_queue_cnt_d -= 1;

        // Decrement the counter of remaining vector elements waiting to be used
        commit_cnt_d = commit_cnt_q - NrLanes * (1 << (int'(EW64) - vinsn_commit.vtype.vsew));
        if (commit_cnt_q < (NrLanes * (1 << (int'(EW64) - vinsn_commit.vtype.vsew))))
          commit_cnt_d = '0;
      end

    //////////////////////////////////////////////
    //  Receive and handle grants from the VRF  //
    //////////////////////////////////////////////
    for (int lane = 0; lane < NrLanes; lane++) begin: result_write
      // Update the final gnt vector
      result_final_gnt_d[lane] |= masku_result_final_gnt_i[lane];

      // Received a grant from the VRF.
      // Deactivate the request, but do not bump the pointers for now.
      if (masku_result_req_o[lane] && masku_result_gnt_i[lane]) begin
        result_queue_valid_d[result_queue_read_pnt_q][lane] = 1'b0;
        result_queue_d[result_queue_read_pnt_q][lane]       = '0;
        // Reset the final gnt vector since we are now waiting for another final gnt
        result_final_gnt_d[lane] = 1'b0;
        if (vinsn_commit.op == VIOTA)
          iota_write_pending_d[lane] = !masku_result_final_gnt_i[lane];
      end
    end: result_write

    // All lanes accepted the VRF request
    if (!(|result_queue_valid_d[result_queue_read_pnt_q]) &&
      (vinsn_commit.op == VIOTA ? !(|iota_write_pending_d) :
        (&result_final_gnt_d || (commit_cnt_q > (NrLanes * DataWidth)))))
      // There is something waiting to be written
      if (!result_queue_empty) begin
        // Increment the read pointer
        if (result_queue_read_pnt_q == ResultQueueDepth-1)
          result_queue_read_pnt_d = 0;
        else
          result_queue_read_pnt_d = result_queue_read_pnt_q + 1;

        // Decrement the counter of results waiting to be written
        result_queue_cnt_d -= 1;

        // Reset the queue
        result_queue_d[result_queue_read_pnt_q] = '0;

        // Decrement the counter of remaining vector elements waiting to be written
        commit_cnt_d = commit_cnt_q - vlen_t'(committed_elements);
        if (commit_cnt_q < committed_elements)
          commit_cnt_d = '0;
      end

    ///////////////////////////
    // Commit scalar results //
    ///////////////////////////

    // The scalar result has been sent to and acknowledged by the dispatcher
    if (vinsn_commit.op inside {[VCPOP:VFIRST]} && result_scalar_valid_o == 1) begin

      // reset result_scalar
      result_scalar_d       = '0;
      result_scalar_valid_d = '0;

      // reset the popcount and vfirst_count
      popcount_d     = '0;
      vfirst_count_d = '0;
    end

    // Finished committing the results of a vector instruction
    // Some instructions forward operands to the lanes before writing the VRF
    // In this case, wait for the lanes to be written
    if (vinsn_commit_valid && commit_cnt_d == '0 &&
      (vinsn_commit.op == VIOTA ? !iota_tx_valid_d :
        (!(vinsn_commit.op inside {[VMFEQ:VID], [VMSGT:VMSBC]}) || &result_final_gnt_d))) begin
      // Mark the vector instruction as being done
      pe_resp.vinsn_done[vinsn_commit.id] = 1'b1;

      // Update the commit counters and pointers
      vinsn_queue_d.commit_cnt -= 1;
    end

    //////////////////////////////
    //  Accept new instruction  //
    //////////////////////////////

    // Trim the slide stride if it is higher than NrLanes * 64
    // and we have a VSLIDEUP, as the mask bits with index lower than
    // this stride are not used and therefore not sent to the MASKU
    if (pe_req_i.stride >= NrLanes * 64)
      trimmed_stride = pe_req_i.stride - ((pe_req_i.stride >> NrLanes * 64) << NrLanes * 64);

    if (!vinsn_queue_full && pe_req_valid_i && !vinsn_running_q[pe_req_i.id] &&
        (!pe_req_i.vm || pe_req_i.vfu == VFU_MaskUnit)) begin
      vinsn_queue_d.vinsn[0]       = pe_req_i;
      vinsn_running_d[pe_req_i.id] = 1'b1;

      // Initialize counters
      if (vinsn_queue_d.issue_cnt == '0) begin
        if (pe_req_i.op inside{[VCPOP:VFIRST]}) begin
          issue_cnt_d = pe_req_i.vl_org;
          read_cnt_d  = pe_req_i.vl_org;
        end else begin
          issue_cnt_d = pe_req_i.vl;
          read_cnt_d  = pe_req_i.vl;
        end


        // Trim skipped words
        if (pe_req_i.op == VSLIDEUP) begin
          issue_cnt_d -= vlen_t'(trimmed_stride);
          case (pe_req_i.vtype.vsew)
            EW8:  begin
              read_cnt_d -= (vlen_t'(trimmed_stride) >> $clog2(NrLanes << 3)) << $clog2(NrLanes << 3);
              mask_pnt_d  = (vlen_t'(trimmed_stride) >> $clog2(NrLanes << 3)) << $clog2(NrLanes << 3);
            end
            EW16: begin
              read_cnt_d -= (vlen_t'(trimmed_stride) >> $clog2(NrLanes << 2)) << $clog2(NrLanes << 2);
              mask_pnt_d  = (vlen_t'(trimmed_stride) >> $clog2(NrLanes << 2)) << $clog2(NrLanes << 2);
            end
            EW32: begin
              read_cnt_d -= (vlen_t'(trimmed_stride) >> $clog2(NrLanes << 1)) << $clog2(NrLanes << 1);
              mask_pnt_d  = (vlen_t'(trimmed_stride) >> $clog2(NrLanes << 1)) << $clog2(NrLanes << 1);
            end
            EW64: begin
              read_cnt_d -= (vlen_t'(trimmed_stride) >> $clog2(NrLanes)) << $clog2(NrLanes);
              mask_pnt_d  = (vlen_t'(trimmed_stride) >> $clog2(NrLanes)) << $clog2(NrLanes);
            end
            default:;
          endcase
        end

        // Reset the final grant vector
        // Be aware: this works only if the insn queue length is 1

        result_final_gnt_d = '0;
        if (pe_req_i.op == VIOTA)
          iota_tx_d = '0;
      end
      if (vinsn_queue_d.commit_cnt == '0) begin
        commit_cnt_d = pe_req_i.vl;
        // Trim skipped words
        if (pe_req_i.op == VSLIDEUP)
          commit_cnt_d -= vlen_t'(trimmed_stride);
      end

      // Bump pointers and counters of the vector instruction queue
      vinsn_queue_d.issue_cnt += 1;
      vinsn_queue_d.commit_cnt += 1;
    end
  end: p_masku

  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      vinsn_running_q    <= '0;
      read_cnt_q         <= '0;
      issue_cnt_q        <= '0;
      commit_cnt_q       <= '0;
      vrf_pnt_q          <= '0;
      mask_pnt_q         <= '0;
      pe_resp_o          <= '0;
      result_final_gnt_q <= '0;
      popcount_q         <= '0;
      vfirst_count_q     <= '0;
      in_ready_threshold_q    <= '0;
      iota_tx_o              <= '0;
      iota_tx_valid_o        <= 1'b0;
      iota_write_pending_q   <= '0;
    end else begin
      vinsn_running_q    <= vinsn_running_d;
      read_cnt_q         <= read_cnt_d;
      issue_cnt_q        <= issue_cnt_d;
      commit_cnt_q       <= commit_cnt_d;
      vrf_pnt_q          <= vrf_pnt_d;
      mask_pnt_q         <= mask_pnt_d;
      pe_resp_o          <= pe_resp;
      result_final_gnt_q <= result_final_gnt_d;
      popcount_q         <= popcount_d;
      vfirst_count_q     <= vfirst_count_d;
      in_ready_threshold_q    <=       in_ready_threshold_d;
      iota_tx_o              <= iota_tx_d;
      iota_tx_valid_o        <= iota_tx_valid_d;
      iota_write_pending_q   <= iota_write_pending_d;
    end
  end

endmodule : masku
