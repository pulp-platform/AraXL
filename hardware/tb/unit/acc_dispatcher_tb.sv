// Copyright 2026 ETH Zurich and University of Bologna.
// Solderpad Hardware License, Version 0.51, see LICENSE for details.
// SPDX-License-Identifier: SHL-0.51

// A stalled request must move from speculative to dispatched accounting once.
module acc_dispatcher_tb;
  import ariane_pkg::*;
  import riscv::*;

  logic clk = 0;
  always #5 clk = ~clk;
  logic rst_n;
  scoreboard_entry_t issue_instr;
  logic issue_hs, issue_stall;
  fu_data_t fu_data;
  scoreboard_entry_t [NR_COMMIT_PORTS-1:0] commit_instr;
  acc_pkg::accelerator_req_t req;
  acc_pkg::accelerator_resp_t resp;
  int accepted;

  acc_dispatcher dut (
    .clk_i(clk), .rst_ni(rst_n), .acc_cons_en_i(1'b1), .fcsr_frm_i('0),
    .dirty_v_state_o(), .issue_instr_i(issue_instr), .issue_instr_hs_i(issue_hs),
    .issue_stall_o(issue_stall), .fu_data_i(fu_data), .commit_instr_i(commit_instr),
    .acc_trans_id_o(), .acc_result_o(), .acc_valid_o(), .acc_exception_o(),
    .acc_valid_ex_o(), .commit_ack_i('0), .commit_st_barrier_i(1'b0),
    .acc_no_st_pending_i(1'b1), .ctrl_halt_o(), .flush_unissued_instr_i(1'b0),
    .flush_ex_i(1'b0), .acc_req_o(req), .acc_resp_i(resp)
  );

  always @(posedge clk) if (rst_n && req.req_valid && resp.req_ready) accepted++;

  task automatic reset_case;
    @(negedge clk);
    rst_n = 0;
    issue_instr = '0;
    issue_hs = 0;
    fu_data = '0;
    commit_instr = '0;
    resp = '0;
    accepted = 0;
    repeat (3) @(negedge clk);
    rst_n = 1;
  endtask

  task automatic issue(input fu_op op, input int id);
    @(negedge clk);
    issue_instr = '0;
    issue_instr.fu = ACCEL;
    issue_instr.op = op;
    fu_data = '0;
    fu_data.operation = op;
    fu_data.trans_id = TRANS_ID_BITS'(id);
    case (op)
      ACCEL_OP_LOAD:  fu_data.imm = 64'h02007007; // vle64.v v0, (zero)
      ACCEL_OP_STORE: fu_data.imm = 64'h02007027; // vse64.v v0, (zero)
      default:       fu_data.imm = 64'h022180d7; // vadd.vv v1, v2, v3
    endcase
    issue_hs = 1;
    @(negedge clk);
    issue_hs = 0;
    commit_instr = '0;
    commit_instr[0].fu = ACCEL;
    commit_instr[0].trans_id = TRANS_ID_BITS'(id);
  endtask

  task automatic test_pending(input int stall_cycles, input bit store);
    reset_case();
    // Occupy the request register with an older non-memory instruction.
    issue(ACCEL_OP, 0);
    wait (req.req_valid);
    @(negedge clk);
    // The following memory instruction must remain queued while the register
    // holds the older instruction and the accelerator deasserts readiness.
    issue(store ? ACCEL_OP_STORE : ACCEL_OP_LOAD, 1);
    wait (dut.acc_req_valid);
    repeat (stall_cycles) begin
      @(negedge clk);
      if (dut.acc_insn_queue_pop)
        $fatal(1, "Queued memory request consumed while request register is full");
    end
    resp.req_ready = 1;
    wait (accepted == 2);
    @(negedge clk);
    resp.req_ready = 0;
    commit_instr = '0;
    repeat (3) @(negedge clk);

    // Completion of the single memory operation must release scalar memory
    // issue. Repeated VALID cycles must not leave phantom pending operations.
    issue_instr = '0;
    issue_instr.fu = store ? LOAD : STORE;
    if (!issue_stall) begin
      #1;
      if (!issue_stall) $fatal(1, "Scalar memory issue did not wait for completion");
    end
    if (store) resp.store_complete = 1;
    else resp.load_complete = 1;
    @(negedge clk);
    resp.store_complete = 0;
    resp.load_complete = 0;
    #1;
    if (issue_stall)
      $fatal(1, "Scalar memory issue remains blocked after one completion: store=%0d stall=%0d",
             store, stall_cycles);
    if (accepted != 2) $fatal(1, "Lost or duplicated accelerator request");
  endtask

  initial begin
    rst_n = 0;
    for (int delay_cycles = 2; delay_cycles <= 16; delay_cycles *= 2) begin
      test_pending(delay_cycles, 1);
      test_pending(delay_cycles, 0);
      $display("PASS accelerator dispatch: stall_cycles=%0d loads and stores", delay_cycles);
    end
    $finish;
  end

  initial begin
    #100000;
    $fatal(1, "Accelerator dispatcher regression timed out");
  end
endmodule
