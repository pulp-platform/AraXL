// Copyright 2026 ETH Zurich and University of Bologna.
// Solderpad Hardware License, Version 0.51, see LICENSE for details.
// SPDX-License-Identifier: SHL-0.51

module valu_reduction_case #(parameter int C = 2)(output logic done);
  import ara_pkg::*;
  import rvv_pkg::*;
  logic clk = 0, rst_n = 0;
  always #5 clk = ~clk;
  vfu_operation_t op;
  logic op_valid, op_ready;
  logic [NrVInsn-1:0] retired;
  elen_t [1:0] operands;
  logic [1:0] valid, ready;
  logic write_req, write_gnt, red_valid, red_ready, return_valid, return_ready;
  logic red_completed;
  elen_t write_data;
  logic [9:0] write_addr;
  logic [ELENB-1:0] write_be;
  valu #(.NrLanes(4), .vaddr_t(logic [9:0])) dut (
    .clk_i(clk), .rst_ni(rst_n), .lane_id_i('0), .cluster_id_i('0),
    .num_clusters_i(num_cluster_t'($clog2(C))), .vxsat_flag_o(), .alu_vxrm_i('0),
    .vfu_operation_i(op), .vfu_operation_valid_i(op_valid), .alu_ready_o(op_ready),
    .alu_vinsn_done_o(retired), .alu_operand_i(operands), .alu_operand_valid_i(valid),
    .alu_operand_ready_o(ready), .alu_result_req_o(write_req), .alu_result_id_o(),
    .alu_result_addr_o(write_addr), .alu_result_wdata_o(write_data), .alu_result_be_o(write_be),
    .alu_result_gnt_i(write_gnt), .alu_red_valid_o(red_valid), .alu_red_ready_i(red_ready),
    .sldu_operand_i(64'd17), .sldu_alu_valid_i(return_valid), .sldu_alu_ready_o(return_ready),
    .sldu_red_pending_i(1'b0), .sldu_red_completed_i(red_completed), .mask_operand_o(),
    .mask_operand_valid_o(), .mask_operand_ready_i(1'b0), .mask_i('1),
    .mask_valid_i(1'b0), .mask_ready_o());

  task automatic run_reduction(ara_op_e operation, bit vector_dest, int vd);
    int elapsed, writes;
    bit finished, sent, returned, operand_accepted;
    @(negedge clk);
    op = '0;
    op.op = operation;
    op.vfu = VFU_Alu;
    op.vm = 1;
    op.use_vs2 = 1;
    op.use_vd = vector_dest;
    op.vd = 5'(vd);
    op.vl = 1;
    op.vtype.vsew = EW64;
    op_valid = 1;
    do @(posedge clk); while (!op_ready);
    @(negedge clk);
    op_valid = 0;
    // Change live metadata while the buffered reduction owns the result.
    op = '0;
    op.op = VADD;
    op.use_vd = !vector_dest;
    operands = '{64'd17, 64'd0};
    valid = 2'b10;
    finished = 0;
    sent = 0;
    returned = 0;
    writes = 0;
    for (elapsed = 0; elapsed < 200; elapsed++) begin
      red_ready = elapsed >= 11;
      return_valid = sent && !returned && elapsed >= 19;
      red_completed = return_valid;
      // A scalar-only result must retire even when the VRF never grants it.
      write_gnt = vector_dest && write_req && elapsed >= 40;
      @(posedge clk);
      operand_accepted = valid[1] && ready[1];
      if (red_valid && red_ready) sent = 1;
      if (return_valid && return_ready) returned = 1;
      if (write_req && !vector_dest)
        $fatal(1, "C=%0d scalar reduction requested a write to v%0d", C, vd);
      if (write_req && write_gnt) begin
        if (write_data != 17 || write_addr != 10'(vaddr(5'(vd), 4)))
          $fatal(1, "Ordinary vector reduction lost its destination/result");
        writes++;
      end
      if (retired[0]) finished = 1;
      @(negedge clk);
      // Hold VALID across the sampling edge in both event-driven backends.
      if (operand_accepted) valid[1] = 0;
      if (finished) break;
    end
    if (!finished || !sent || !returned || writes != int'(vector_dest))
      $fatal(1, "C=%0d reduction failed to retire: sent=%0d returned=%0d writes=%0d vector=%0d", C, sent, returned, writes, vector_dest);
    valid = '0;
    return_valid = 0;
    red_completed = 0;
    repeat (2) @(negedge clk);
  endtask

  task automatic run_whole_move(vew_e sew);
    int elements_per_word, prestart, consumed, writes;
    elen_t data[2];
    bit accepted;
    elements_per_word = ELENB >> sew;
    prestart = elements_per_word - 1;
    consumed = 0;
    writes = 0;
    data = '{64'h0305070b0d111317, 64'h1d1f25292b2f353b};
    @(negedge clk);
    op = '0;
    op.op = VMVNR;
    op.vfu = VFU_Alu;
    op.vm = 1;
    op.use_vs1 = 1;
    op.use_vd = 1;
    op.vd = 16;
    // The lane sequencer has already removed the fully skipped source word.
    op.vl = vlen_t'(2 * elements_per_word);
    op.vstart = vlen_t'(elements_per_word + prestart);
    op.vtype.vsew = sew;
    op_valid = 1;
    do @(posedge clk); while (!op_ready);
    @(negedge clk);
    op_valid = 0;
    for (int cycle = 0; cycle < 60; cycle++) begin
      valid[0] = consumed < 2;
      operands[0] = consumed < 2 ? data[consumed] : '0;
      write_gnt = cycle >= 15;
      @(posedge clk);
      accepted = valid[0] && ready[0];
      if (write_req) begin
        if (writes >= 2 || write_data != data[writes] ||
            write_addr != 10'(vaddr(16, 4) + 1 + writes) ||
            write_be != ~be(writes == 0 ? 4'(prestart) : 4'd0, sew))
          $fatal(1,"Whole move lost data, address or restart mask C=%0d SEW=%0d word=%0d",C,sew,writes);
        if (write_gnt) writes++;
      end
      if (retired[0]) begin
        if (writes != 2 || consumed != 2) $fatal(1,"Whole move retired early");
        @(negedge clk);
        valid = '0;
        write_gnt = 0;
        return;
      end
      @(negedge clk);
      if (accepted) consumed++;
    end
    $fatal(1,"Whole move failed to retire");
  endtask

  initial begin
    done = 0;
    op = '0;
    op_valid = 0;
    valid = '0;
    operands = '0;
    write_gnt = 0;
    red_ready = 0;
    return_valid = 0;
    red_completed = 0;
    repeat (3) @(negedge clk);
    rst_n = 1;
    for (int i = 0; i < 3; i++) begin
      run_reduction(VREDSUM, 0, i == 0 ? 0 : i == 1 ? 8 : 31);
      run_reduction(VREDMIN, 0, i == 0 ? 0 : i == 1 ? 8 : 31);
      run_reduction(VREDSUM, 1, 8);
      run_reduction(VREDMIN, 1, 8);
    end
    $display("PASS scalar reduction preservation: C=%0d cases=12", C);
    for (int ew = 0; ew < 4; ew++) run_whole_move(vew_e'(ew));
    $display("PASS whole-register move restart: C=%0d cases=4", C);
    done = 1;
  end
endmodule

module valu_tb;
  logic [3:0] done;
  for (genvar config_id = 0; config_id < 4; config_id++) begin : configs
    localparam int C = 2 << config_id;
    valu_reduction_case #(.C(C)) cases(done[config_id]);
  end
  initial begin
    wait (&done);
    $display("VALU REGRESSION PASS");
    $finish;
  end
  initial begin
    #1000000;
    $fatal(1, "valu regression timed out");
  end
endmodule
