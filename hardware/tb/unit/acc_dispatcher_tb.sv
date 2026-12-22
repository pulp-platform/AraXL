// Copyright 2026 ETH Zurich and University of Bologna.
// Solderpad Hardware License, Version 0.51, see LICENSE for details.
// SPDX-License-Identifier: SHL-0.51

`include "ara/intf_typedef.svh"

// A stalled request must move from speculative to dispatched accounting once.
module acc_dispatcher_tb;
  import ariane_pkg::*;
  import riscv::*;

  localparam config_pkg::cva6_cfg_t CVA6Cfg =
      build_config_pkg::build_config(cva6_config_pkg::cva6_cfg);
  `CVA6_TYPEDEF_EXCEPTION(exception_t, CVA6Cfg)
  `CVA6_INTF_TYPEDEF_ACC_REQ(accelerator_req_t, CVA6Cfg, fpnew_pkg::roundmode_e)
  `CVA6_INTF_TYPEDEF_ACC_RESP(accelerator_resp_t, CVA6Cfg, exception_t)
  `CVA6_INTF_TYPEDEF_MMU_REQ(acc_mmu_req_t, CVA6Cfg)
  `CVA6_INTF_TYPEDEF_MMU_RESP(acc_mmu_resp_t, CVA6Cfg, exception_t)
  `CVA6_INTF_TYPEDEF_CVA6_TO_ACC(cva6_to_acc_t, accelerator_req_t, acc_mmu_resp_t)
  `CVA6_INTF_TYPEDEF_ACC_TO_CVA6(acc_to_cva6_t, accelerator_resp_t, acc_mmu_req_t)

  typedef logic [CVA6Cfg.TRANS_ID_BITS-1:0] trans_id_t;
  typedef logic [CVA6Cfg.XLEN-1:0] xlen_t;
  typedef struct packed {
    fu_t fu;
    fu_op op;
    trans_id_t trans_id;
    logic valid;
    exception_t ex;
  } scoreboard_entry_t;
  typedef struct packed {
    fu_t fu;
    fu_op operation;
    xlen_t operand_a;
    xlen_t operand_b;
    xlen_t imm;
    trans_id_t trans_id;
  } fu_data_t;

  logic clk = 0;
  always #5 clk = ~clk;
  logic rst_n;
  scoreboard_entry_t issue_instr;
  logic issue_hs, issue_stall;
  fu_data_t fu_data;
  scoreboard_entry_t [CVA6Cfg.NrCommitPorts-1:0] commit_instr;
  cva6_to_acc_t req;
  acc_to_cva6_t resp;
  int accepted;

  acc_dispatcher #(
    .CVA6Cfg(CVA6Cfg), .exception_t(exception_t), .fu_data_t(fu_data_t),
    .scoreboard_entry_t(scoreboard_entry_t),
    .acc_req_t(cva6_to_acc_t), .acc_resp_t(acc_to_cva6_t),
    .accelerator_req_t(accelerator_req_t), .accelerator_resp_t(accelerator_resp_t),
    .acc_mmu_req_t(acc_mmu_req_t), .acc_mmu_resp_t(acc_mmu_resp_t)
  ) dut (
    .clk_i(clk), .rst_ni(rst_n), .acc_cons_en_i(1'b1), .fcsr_frm_i('0),
    .acc_fflags_valid_o(), .acc_fflags_o(),
    .ld_st_priv_lvl_i(PRIV_LVL_M), .sum_i(1'b0), .pmpcfg_i('0), .pmpaddr_i('0),
    .acc_mmu_en_i(1'b0), .acc_mmu_req_o(), .acc_mmu_resp_i('0),
    .dirty_v_state_o(), .issue_instr_i(issue_instr), .issue_instr_hs_i(issue_hs),
    .issue_stall_o(issue_stall), .fu_data_i(fu_data), .commit_instr_i(commit_instr),
    .acc_trans_id_o(), .acc_result_o(), .acc_valid_o(), .acc_exception_o(),
    .acc_valid_ex_o(), .commit_ack_i('0), .commit_st_barrier_i(1'b0),
    .acc_no_st_pending_i(1'b1), .ctrl_halt_o(), .flush_unissued_instr_i(1'b0),
    .acc_stall_st_pending_o(), .dcache_req_ports_i('0), .csr_addr_i('0),
    .flush_pipeline_o(), .single_step_o(), .acc_dcache_req_ports_o(),
    .acc_dcache_req_ports_i('0), .inval_ready_i(1'b0), .inval_valid_o(), .inval_addr_o(),
    .flush_ex_i(1'b0), .acc_req_o(req), .acc_resp_i(resp)
  );

  always @(posedge clk) if (rst_n && req.acc_req.req_valid && resp.acc_resp.req_ready) accepted++;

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
    fu_data.trans_id = trans_id_t'(id);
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
    commit_instr[0].trans_id = trans_id_t'(id);
  endtask

  task automatic test_pending(input int stall_cycles, input bit store);
    reset_case();
    // Keep the accelerator stalled and occupy both slots of the request spill register.
    issue(ACCEL_OP, 0);
    wait (req.acc_req.req_valid);
    issue(ACCEL_OP, 1);
    wait (!dut.acc_req_ready);
    // The following memory instruction must remain in the instruction queue.
    issue(store ? ACCEL_OP_STORE : ACCEL_OP_LOAD, 2);
    wait (dut.acc_req_valid);
    repeat (stall_cycles) begin
      @(negedge clk);
      if (dut.acc_insn_queue_pop)
        $fatal(1, "Queued memory request consumed while request register is full");
    end
    resp.acc_resp.req_ready = 1;
    wait (accepted == 3);
    @(negedge clk);
    resp.acc_resp.req_ready = 0;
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
    if (store) resp.acc_resp.store_complete = 1;
    else resp.acc_resp.load_complete = 1;
    @(negedge clk);
    resp.acc_resp.store_complete = 0;
    resp.acc_resp.load_complete = 0;
    #1;
    if (issue_stall)
      $fatal(1, "Scalar memory issue remains blocked after one completion: store=%0d stall=%0d",
             store, stall_cycles);
    if (accepted != 3) $fatal(1, "Lost or duplicated accelerator request");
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
