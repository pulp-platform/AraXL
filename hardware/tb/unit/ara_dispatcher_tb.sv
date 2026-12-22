// Copyright 2026 ETH Zurich and University of Bologna.
// Solderpad Hardware License, Version 0.51, see LICENSE for details.
// SPDX-License-Identifier: SHL-0.51

`include "ara/intf_typedef.svh"

package ara_dispatcher_tb_pkg;
  localparam config_pkg::cva6_cfg_t CVA6Cfg =
      build_config_pkg::build_config(cva6_config_pkg::cva6_cfg);
  `CVA6_TYPEDEF_EXCEPTION(exception_t, CVA6Cfg)
  `CVA6_INTF_TYPEDEF_ACC_REQ(accelerator_req_t, CVA6Cfg, fpnew_pkg::roundmode_e)
  `CVA6_INTF_TYPEDEF_ACC_RESP(accelerator_resp_t, CVA6Cfg, exception_t)
  `ARA_TYPEDEF_RESP(ara_resp_t, exception_t)
endpackage

// Reshuffling, mask decode and runtime configuration share one DUT target.
module ara_dispatcher_reshuffle_case(output logic done = 0);
  import ara_pkg::*;
  import rvv_pkg::*;
  import ara_dispatcher_tb_pkg::*;

  logic clk = 0, rst_n = 0;
  always #5 clk = ~clk;
  num_cluster_t log_clusters;
  id_cluster_t cluster_id;
  accelerator_req_t req;
  accelerator_resp_t resp;
  ara_req_t backend_req;
  logic backend_valid, backend_resp_valid;
  logic backend_ready = 1;
  logic backend_idle = 1;
  ara_resp_t backend_resp = '0;
  // Delay transfer completion independently from the backend request response.
  logic store_complete = 0, rs_load_complete = 0;
  logic store_pending = 0;

  ara_dispatcher #(
    .NrLanes(4), .CVA6Cfg(CVA6Cfg),
    .accelerator_req_t(accelerator_req_t), .accelerator_resp_t(accelerator_resp_t),
    .ara_req_t(ara_req_t), .ara_resp_t(ara_resp_t)
  ) dut (
    .clk_i(clk), .rst_ni(rst_n), .num_clusters_i(log_clusters),
    .cluster_id_i(cluster_id), .acc_req_i(req), .acc_resp_o(resp),
    .ara_req_o(backend_req), .ara_req_valid_o(backend_valid),
    .ara_req_ready_i(backend_ready), .ara_resp_i(backend_resp), .ara_resp_valid_i(backend_resp_valid),
    .ara_idle_i(backend_idle), .fflags_ex_i('0), .fflags_ex_valid_i('0),
    .vxsat_flag_i('0), .alu_vxrm_o(), .core_st_pending_o(),
    .load_complete_i(1'b0), .store_complete_i(store_complete),
    .rs_load_complete_i(rs_load_complete), .store_pending_i(store_pending));

  function automatic logic [31:0] vle(input vew_e width, input logic [4:0] vd = 16);
    logic [31:0] funct3;
    funct3 = width == EW8 ? 0 : 32'(width) + 4;
    // vm=1, rs1=x1, unit-stride load.
    return (32'b1 << 25) | (32'b1 << 15) | (funct3 << 12) | (32'(vd) << 7) | 7;
  endfunction

  task automatic configure(input int vl, input vew_e width);
    @(negedge clk);
    // vsetvli x5, x1, e<width>, m8, ta, ma.
    req.insn = ((32'hc3 | (32'(width) << 3)) << 20) |
                     (32'b1 << 15) | (7 << 12) | (5 << 7) | 32'h57;
    req.rs1 = 64'(vl);
    req.req_valid = 1;
    req.resp_ready = 1;
    #1;
    if (!resp.req_ready || resp.exception.valid || resp.result != 64'(vl))
      $fatal(1, "Configuration failed VL=%0d EW=%0d", vl, width);
    @(posedge clk);
    @(negedge clk);
    req.req_valid = 0;
  endtask

  task automatic check_float_scalar_move();
    rst_n = 0;
    req = '0;
    backend_resp_valid = 0;
    log_clusters = num_cluster_t'(1);
    cluster_id = '0;
    repeat (2) @(negedge clk);
    rst_n = 1;

    configure(8, EW8);
    req.insn = vle(EW8, 0);
    req.req_valid = 1;
    @(posedge clk);
    @(negedge clk);
    backend_resp_valid = 1;
    @(posedge clk);
    @(negedge clk);
    backend_resp_valid = 0;
    req.req_valid = 0;

    configure(8, EW64);
    // vfmv.v.f v16, f0. The instruction encodes zero in its unused vs2 field.
    req.insn = 32'h5e005857;
    req.req_valid = 1;
    #1;
    if (!resp.req_ready || resp.exception.valid || dut.reshuffle_req_d != 0 ||
        dut.ara_req_d.use_vs2 || !dut.ara_req_d.use_scalar_op)
      $fatal(1, "vfmv.v.f requested a vector source or reshuffle");
    @(negedge clk);
    req.req_valid = 0;
  endtask

  // The internal mask tag must remain illegal as a software-selected element width.
  task automatic check_mask_tag_is_not_sew();
    rst_n = 0;
    req = '0;
    backend_resp_valid = 0;
    log_clusters = num_cluster_t'(1);
    cluster_id = '0;
    repeat (2) @(negedge clk);
    rst_n = 1;
    // vsetvli x5, x1, e128, m1, ta, ma
    req.insn = (32'he0 << 20) | (1 << 15) | (7 << 12) | (5 << 7) | 32'h57;
    req.rs1 = 1;
    req.req_valid = 1;
    req.resp_ready = 1;
    #1;
    if (!resp.req_ready || !dut.vtype_d.vill || dut.vl_cluster_d != 0 ||
        dut.ara_req_valid_d)
      $fatal(1, "The internal EW8_MASK tag became a legal architectural SEW");
    @(negedge clk);
    req.req_valid = 0;
  endtask

  task automatic check_case(input int clusters, input int cluster,
                            input vew_e width, input int vl);
    vew_e old_width;
    bit expect_reshuffle;
    old_width = width == EW8 ? EW64 : EW8;
    expect_reshuffle = vl != (VLENB >> width) * clusters;
    rst_n = 0;
    req = '0;
    backend_resp_valid = 0;
    log_clusters = num_cluster_t'($clog2(clusters));
    cluster_id = id_cluster_t'(cluster);
    repeat (2) @(negedge clk);
    rst_n = 1;

    // Seed the register's EEW through real decoded instructions. Every cluster
    // gets four elements; no forced internal dispatcher state is needed.
    configure(4 * clusters, old_width);
    req.insn = vle(old_width);
    req.req_valid = 1;
    #1;
    if (resp.exception.valid) $fatal(1, "Seed load rejected");
    @(posedge clk);
    @(negedge clk);
    backend_resp_valid = 1;
    #1;
    if (!resp.req_ready || resp.exception.valid) $fatal(1, "Seed load not acknowledged");
    @(posedge clk);
    @(negedge clk);
    backend_resp_valid = 0;
    req.req_valid = 0;

    configure(vl, width);
    req.insn = vle(width);
    req.req_valid = 1;
    #1;
    if (resp.exception.valid || dut.reshuffle_req_d[0] != expect_reshuffle)
      $fatal(1, "C=%0d cluster=%0d EW=%0d VL=%0d: expected reshuffle=%0d, got=%0d",
             clusters, cluster, width, vl, expect_reshuffle, dut.reshuffle_req_d[0]);
    if (expect_reshuffle && (resp.req_ready || resp.load_complete))
      $fatal(1, "C=%0d cluster=%0d EW=%0d VL=%0d: load completed before reshuffle",
             clusters, cluster, width, vl);
    // Observe the actual backend operation, including the injected store.
    repeat (2) @(posedge clk);
    @(negedge clk);
    if (!backend_valid || backend_req.is_reshuffle != expect_reshuffle ||
        backend_req.op != (expect_reshuffle ? VSE : VLE))
      $fatal(1, "Incorrect backend operation C=%0d cluster=%0d EW=%0d VL=%0d",
             clusters, cluster, width, vl);
  endtask

  task automatic check_mask_transfer(input int clusters, input int cluster, input bit store);
    rst_n = 0;
    req = '0;
    backend_resp_valid = 0;
    log_clusters = num_cluster_t'($clog2(clusters));
    cluster_id = id_cluster_t'(cluster);
    repeat (2) @(negedge clk);
    rst_n = 1;

    configure(1, EW8);
    // vlm.v/vsm.v v0, (x1)
    req.insn = (32'b1 << 25) | (32'hb << 20) | (32'b1 << 15) |
                     (store ? 32'h27 : 32'h07);
    req.req_valid = 1;
    #1;
    if (resp.exception.valid || dut.ara_req_valid_d != (cluster == 0))
      $fatal(1, "C=%0d cluster=%0d unexpected mask transfer participation", clusters, cluster);
    if (cluster == 0 && (!dut.ara_req_d.use_eew1 || dut.ara_req_d.vl != 1 ||
                         dut.ara_req_d.vl_cluster != 1))
      $fatal(1, "C=%0d mask transfer lost bit or byte counts", clusters);
    if (cluster != 0 && (!resp.req_ready || !(store ? resp.store_complete : resp.load_complete)))
      $fatal(1, "C=%0d cluster=%0d inactive mask transfer did not complete locally", clusters, cluster);
    @(negedge clk);
    req.req_valid = 0;
  endtask

  // Exercise both formats through the real reshuffle FSM, including delayed completion.
  task automatic finish_layout_reshuffle(input int clusters, input int reg_index,
                                         input vew_e old_layout, input vew_e new_layout);
    int cycles;
    cycles = 0;
    while (!(backend_valid && backend_req.is_reshuffle && backend_req.op == VSE)) begin
      @(negedge clk);
      cycles++;
      if (cycles > 20) $fatal(1, "No reshuffle store for v%0d", reg_index);
    end
    if (backend_req.vs1 != reg_index || backend_req.eew_vs1 != data_eew(old_layout) ||
        backend_req.vtype.vsew != data_eew(old_layout) || backend_req.vstart != 0 ||
        backend_req.use_eew1 != (old_layout == EW8_MASK) ||
        backend_req.vl != (VLENB >> data_eew(old_layout)) ||
        backend_req.vl_cluster != (old_layout == EW8_MASK ? VLEN * clusters :
            (VLENB >> old_layout) * clusters))
      $fatal(1, "Wrong reshuffle store metadata C=%0d v%0d", clusters, reg_index);
    backend_resp_valid = 1;
    @(negedge clk);
    backend_resp_valid = 0;
    repeat (4) begin
      @(negedge clk);
      if (backend_valid || resp.req_ready || dut.eew_q[reg_index] != old_layout)
        $fatal(1, "Reshuffle advanced before store completion: v%0d valid=%0b ready=%0b layout=%0d expected=%0d state=%0d",
               reg_index, backend_valid, resp.req_ready, dut.eew_q[reg_index], old_layout, dut.state_q);
    end
    store_complete = 1;
    @(negedge clk);
    store_complete = 0;
    cycles = 0;
    while (!(backend_valid && backend_req.is_reshuffle && backend_req.op == VLE)) begin
      @(negedge clk);
      cycles++;
      if (cycles > 20) $fatal(1, "No reshuffle reload for v%0d", reg_index);
    end
    if (backend_req.vd != reg_index || backend_req.vtype.vsew != data_eew(new_layout) || backend_req.vstart != 0 ||
        backend_req.use_eew1 != (new_layout == EW8_MASK) ||
        backend_req.vl != (VLENB >> data_eew(new_layout)) ||
        backend_req.vl_cluster != (new_layout == EW8_MASK ? VLEN * clusters :
            (VLENB >> new_layout) * clusters))
      $fatal(1, "Wrong reshuffle reload metadata C=%0d v%0d", clusters, reg_index);
    backend_resp_valid = 1;
    @(negedge clk);
    backend_resp_valid = 0;
    repeat (4) begin
      @(negedge clk);
      if (backend_valid || resp.req_ready || dut.eew_q[reg_index] != old_layout)
        $fatal(1, "Reshuffle published metadata before reload completion");
    end
    rs_load_complete = 1;
    @(negedge clk);
    rs_load_complete = 0;
    @(negedge clk);
    if (dut.eew_q[reg_index] != new_layout)
      $fatal(1, "Reshuffle did not publish its completed layout");
  endtask

  task automatic hold_layout_for_store(input int clusters, input int cluster);
    repeat (4) begin
      @(negedge clk);
      if (backend_valid || resp.req_ready || resp.resp_valid ||
          dut.mask_instr_cnt_d != dut.mask_instr_cnt_q)
        $fatal(1, "Layout conversion escaped a pending store C=%0d cluster=%0d", clusters, cluster);
    end
    store_pending = 0;
  endtask

  // A masked count converts v0 before vs2, even on clusters with zero local VL.
  task automatic check_layout_round_trip(input int clusters, input int cluster,
                                        input bit first = 0, input int prefix = 0,
                                        input vew_e seed_width = EW32,
                                        input vew_e store_width = EW16,
                                        input bit delay_store = 0);
    rst_n = 0;
    req = '0;
    backend_resp_valid = 0;
    store_complete = 0;
    rs_load_complete = 0;
    store_pending = 0;
    log_clusters = num_cluster_t'($clog2(clusters));
    cluster_id = id_cluster_t'(cluster);
    repeat (2) @(negedge clk);
    rst_n = 1;
    for (int r = 0; r <= (prefix ? 16 : 8); r += 8) begin
      configure(4 * clusters, seed_width);
      req.insn = vle(seed_width, 5'(r));
      req.req_valid = 1;
      @(negedge clk);
      backend_resp_valid = 1;
      @(negedge clk);
      backend_resp_valid = 0;
      req.req_valid = 0;
    end
    configure(1, EW8);
    // vcpop.m or vfirst.m x5, v8, v0.t
    req.insn = ((prefix ? 32'h14 : 32'h10) << 26) | (8 << 20) |
                    ((prefix != 0 ? prefix : first ? 17 : 16) << 15) |
                    (2 << 12) | ((prefix ? 16 : 5) << 7) | 32'h57;
    store_pending = delay_store;
    req.req_valid = 1;
    if (delay_store) hold_layout_for_store(clusters, cluster);
    finish_layout_reshuffle(clusters, 0, seed_width, EW8_MASK);
    finish_layout_reshuffle(clusters, 8, seed_width, EW8_MASK);
    if (prefix) finish_layout_reshuffle(clusters, 16, seed_width, EW8_MASK);
    // Stop before issuing the count; inspect the following ordinary store instead.
    req.req_valid = 0;
    configure(4 * clusters, store_width);
    // Store v8 at the requested ordinary element width.
    req.insn = vle(store_width, 8) | 32'h20;
    store_pending = delay_store;
    req.req_valid = 1;
    if (delay_store) hold_layout_for_store(clusters, cluster);
    finish_layout_reshuffle(clusters, 8, EW8_MASK, store_width);
    req.req_valid = 0;
  endtask

  task automatic check_slide_mask_layout(input int clusters, input int cluster,
                                         input bit scalar_slide);
    vew_e mask_width;
    mask_width = scalar_slide ? EW32 : EW8;
    rst_n = 0;
    req = '0;
    backend_resp_valid = 0;
    store_complete = 0;
    rs_load_complete = 0;
    store_pending = 0;
    log_clusters = num_cluster_t'($clog2(clusters));
    cluster_id = id_cluster_t'(cluster);
    repeat (2) @(negedge clk);
    rst_n = 1;

    configure(4 * clusters, mask_width);
    for (int reg_index = 0; reg_index <= (scalar_slide ? 0 : 8); reg_index += 8) begin
      req.insn = vle(mask_width, 5'(reg_index));
      req.req_valid = 1;
      @(negedge clk);
      backend_resp_valid = 1;
      @(negedge clk);
      backend_resp_valid = 0;
      req.req_valid = 0;
    end

    configure(3, EW32);
    // vslideup.vx or vfslide1down.vf v16, v8, x1/f1, v0.t.
    req.insn = ((scalar_slide ? 15 : 14) << 26) | (8 << 20) | (1 << 15) |
                     ((scalar_slide ? 5 : 4) << 12) | (16 << 7) | 32'h57;
    req.rs1 = 1;
    req.req_valid = 1;
    store_pending = 1;
    hold_layout_for_store(clusters, cluster);
    finish_layout_reshuffle(clusters, 0, mask_width, EW8_MASK);
    // The generic slide also needs its data source converted to the selected SEW.
    if (!scalar_slide) finish_layout_reshuffle(clusters, 8, mask_width, EW32);
    #1;
    if (!resp.req_ready || resp.exception.valid)
      $fatal(1, "Slide did not resume after the mask reload C=%0d c=%0d", clusters, cluster);
    @(posedge clk);
    #1;
    if (backend_valid != (!scalar_slide || cluster == 0) ||
        (backend_valid && (backend_req.is_reshuffle ||
         backend_req.op != (scalar_slide ? VSLIDEDOWN : VSLIDEUP) ||
         backend_req.direct_slide != !scalar_slide || backend_req.vm != (cluster != 0))))
      $fatal(1, "Wrong slide request after the mask reload C=%0d c=%0d", clusters, cluster);
    @(negedge clk);
    req.req_valid = 0;
    @(negedge clk);
    req.req_valid = 1;
    #1;
    if (!resp.req_ready || resp.exception.valid)
      $fatal(1, "Slide requested another conversion for packed v0 C=%0d c=%0d", clusters, cluster);
    @(negedge clk);
    req.req_valid = 0;
  endtask

  // A later operand may name the register whose layout was just updated.
  task automatic check_aliased_width_reshuffle(input int clusters);
    rst_n = 0;
    req = '0;
    backend_resp_valid = 0;
    store_complete = 0;
    rs_load_complete = 0;
    log_clusters = num_cluster_t'($clog2(clusters));
    cluster_id = '0;
    repeat (2) @(negedge clk);
    rst_n = 1;
    for (int r = 0; r <= 8; r += 8) begin
      configure(4 * clusters, EW32);
      req.insn = vle(EW32, 5'(r));
      req.req_valid = 1;
      @(negedge clk);
      backend_resp_valid = 1;
      @(negedge clk);
      backend_resp_valid = 0;
      req.req_valid = 0;
    end
    configure(4 * clusters, EW16);
    // vadd.vv v8, v8, v0
    req.insn = (32'b1 << 25) | (8 << 20) | (8 << 7) | 32'h57;
    req.req_valid = 1;
    finish_layout_reshuffle(clusters, 8, EW32, EW16);
    finish_layout_reshuffle(clusters, 8, EW16, EW16);
    finish_layout_reshuffle(clusters, 0, EW32, EW16);
    req.req_valid = 0;
  endtask

  // Both local-result and global-reduction responses must be distinguished.
  task automatic check_scalar_phases(input int clusters, input bit first,
                                     input elen_t result);
    rst_n = 0;
    req = '0;
    backend_resp_valid = 0;
    backend_resp = '0;
    backend_ready = 1;
    log_clusters = num_cluster_t'($clog2(clusters));
    cluster_id = '0;
    repeat (2) @(negedge clk);
    rst_n = 1;
    configure(4*clusters, EW8);
    // Uninitialized register metadata avoids a conversion in this phase test.
    req.insn = (32'h10 << 26) | (1 << 25) | (8 << 20) |
                    ((first ? 17 : 16) << 15) | (2 << 12) | (5 << 7) | 32'h57;
    req.req_valid = 1;
    @(negedge clk);
    if (!backend_valid || backend_req.op != (first ? VFIRST : VCPOP))
      $fatal(1, "Missing scalar-mask local phase");
    backend_ready = 0;
    repeat (5) begin
      @(negedge clk);
      if (resp.req_ready || resp.resp_valid)
        $fatal(1, "Scalar mask acknowledged before its local response");
    end
    backend_resp_valid = 1;
    backend_ready = 1;
    #1;
    if (resp.resp_valid) $fatal(1, "Local response was mistaken for final result");
    @(negedge clk);
    backend_resp_valid = 0;
    if (!backend_valid || backend_req.op != (first ? VREDMIN : VREDSUM))
      $fatal(1, "Missing scalar-mask reduction phase");
    backend_ready = 0;
    repeat (7) @(negedge clk);
    backend_ready = 1;
    repeat (3) begin
      #1;
      if (dut.ara_req_d.op != (first ? VREDMIN : VREDSUM) || resp.req_ready)
        $fatal(1, "Lost reduction metadata while waiting for its response");
      @(negedge clk);
    end
    backend_resp.resp = result;
    backend_resp_valid = 1;
    #1;
    if (!resp.req_ready || !resp.resp_valid ||
        resp.result != (first && result == 64'h7fff_ffff_ffff_ffff ? '1 : result))
      $fatal(1, "Wrong final scalar-mask result");
    @(negedge clk);
    backend_resp_valid = 0;
    backend_resp = '0;
    req.req_valid = 0;
  endtask

  task automatic check_prefix_phases(input int clusters, input elen_t boundary,
                                      input int kind = 1, input bit masked = 0,
                                      input logic [4:0] vd = 16);
    ara_op_e native_op;
    native_op = kind == 1 ? VMSBF : kind == 2 ? VMSOF : VMSIF;
    rst_n = 0;
    req = '0;
    backend_resp_valid = 0;
    backend_resp = '0;
    backend_ready = 1;
    log_clusters = num_cluster_t'($clog2(clusters));
    cluster_id = '0;
    repeat (2) @(negedge clk);
    rst_n = 1;
    configure(4*clusters, EW8);
    // Selected first-hit instruction: vd, v8
    req.insn = (32'h14 << 26) | (32'(!masked) << 25) | (8 << 20) |
                    (32'(kind) << 15) | (2 << 12) | (32'(vd) << 7) | 32'h57;
    req.req_valid = 1;
    @(negedge clk);
    if (!backend_valid || backend_req.op != VFIRST)
      $fatal(1, "First-hit mask did not start with a local first-bit search");
    backend_ready = 0;
    repeat (4) @(negedge clk);
    backend_resp_valid = 1;
    backend_ready = 1;
    #1;
    if (resp.req_ready) $fatal(1, "First-hit mask acknowledged its local phase");
    @(negedge clk);
    backend_resp_valid = 0;
    backend_ready = 0;
    repeat (5) @(negedge clk);
    backend_ready = 1;
    repeat (3) begin
      #1;
      if (dut.ara_req_d.op != VREDMIN || resp.req_ready)
        $fatal(1, "First-hit mask lost its reduction while waiting for the global index");
      @(negedge clk);
    end
    backend_resp.resp = boundary;
    backend_resp_valid = 1;
    #1;
    if (!resp.req_ready || !resp.resp_valid || dut.ara_req_d.op != native_op ||
        !dut.ara_req_d.use_vd || !dut.ara_req_d.use_vd_op ||
        dut.ara_req_d.use_vs2 || dut.ara_req_d.vm != !masked ||
        dut.ara_req_d.vd != vd || dut.ara_req_d.scalar_op != boundary ||
        dut.ara_req_d.vl != 4 || dut.ara_req_d.vl_cluster != 4*clusters)
      $fatal(1, "First-hit mask did not issue a full-length prefix-mask write");
    @(negedge clk);
    req.req_valid = 0;
    backend_resp_valid = 0;
    backend_resp = '0;
  endtask

  task automatic check_prefix_illegal(input int clusters, input int scenario, input int kind);
    rst_n = 0;
    req = '0;
    backend_resp_valid = 0;
    backend_ready = 1;
    log_clusters = num_cluster_t'($clog2(clusters));
    cluster_id = '0;
    repeat (2) @(negedge clk);
    rst_n = 1;
    configure(4*clusters, EW8);
    if (scenario == 2) begin
      // csrrw x0, vstart, x1
      req.insn = (32'h008 << 20) | (1 << 15) | (1 << 12) | 32'h73;
      req.rs1 = 1;
      req.req_valid = 1;
      @(negedge clk);
      req.req_valid = 0;
    end
    // Destination overlaps source, masked destination v0, or nonzero vstart.
    req.insn = (32'h14 << 26) | (32'(scenario != 1) << 25) |
                    (8 << 20) | (32'(kind) << 15) | (2 << 12) |
                    (32'(scenario == 0 ? 8 : scenario == 1 ? 0 : 16) << 7) | 32'h57;
    req.req_valid = 1;
    #1;
    if (!resp.req_ready || !resp.resp_valid || !resp.exception.valid ||
        dut.ara_req_valid_d || dut.mask_instr_cnt_d != 0)
      $fatal(1, "First-hit mask accepted illegal scenario %0d", scenario);
    @(negedge clk);
    req.req_valid = 0;
  endtask

  task automatic check_iota(input int clusters);
    rst_n = 0;
    req = '0;
    backend_ready = 1;
    backend_resp_valid = 0;
    log_clusters = num_cluster_t'($clog2(clusters));
    cluster_id = '0;
    repeat (2) @(negedge clk);
    rst_n = 1;
    configure(4*clusters+1, EW32);
    // viota.m v16, v1, v0.t. A single mask source is legal at any LMUL.
    req.insn = (32'h14 << 26) | (1 << 20) | (16 << 15) | (2 << 12) | (16 << 7) | 32'h57;
    req.req_valid = 1;
    backend_idle = 0;
    repeat (3) begin
      @(negedge clk);
      if (backend_valid || resp.req_ready) $fatal(1,"Iota issued ahead of older vector work");
    end
    backend_idle = 1;
    @(negedge clk);
    if (!backend_valid || resp.req_ready || backend_req.op != VIOTA || !backend_req.use_vd ||
        backend_req.use_vs1 || !backend_req.use_vs2 || backend_req.emul != LMUL_8 ||
        backend_req.vl != 5 || backend_req.vl_cluster != 4*clusters+1 || backend_req.vtype.vsew != EW32)
      $fatal(1,"Bad iota decode C=%0d",clusters);
    backend_idle = 0;
    repeat (3) begin
      @(negedge clk);
      if (backend_valid || resp.req_ready) $fatal(1,"Iota reissued or retired before writeback");
    end
    backend_idle = 1;
    #1;
    if (!resp.req_ready || !resp.resp_valid || resp.exception.valid) $fatal(1,"Iota did not retire");
    @(negedge clk);
    req.req_valid = 0;

    for (int kind = 0; kind < 4; kind++) begin
      if (kind == 3) begin
        req.insn = (32'h008 << 20) | (1 << 15) | (1 << 12) | 32'h73;
        req.rs1 = 1;
        req.req_valid = 1;
        @(negedge clk);
      end
      req.insn = (32'h14 << 26) | (32'(kind != 2) << 25) |
                       (32'(kind == 0 ? 21 : 1) << 20) | (16 << 15) | (2 << 12) |
                       (32'(kind == 1 ? 17 : kind == 2 ? 0 : 16) << 7) | 32'h57;
      req.req_valid = 1;
      #1;
      if (!resp.req_ready || !resp.resp_valid || !resp.exception.valid ||
          resp.exception.cause != riscv::ILLEGAL_INSTR || resp.exception.tval != 64'(req.insn) ||
          dut.ara_req_valid_d)
        $fatal(1,"Iota accepted illegal encoding kind=%0d",kind);
      @(negedge clk);
      req.req_valid = 0;
    end
    $display("PASS iota dispatcher: C=%0d decode and retirement",clusters);
  endtask

  task automatic check_vid(input int clusters);
    logic [31:0] vid_encoding;
    int start_index, first_dest_reg;
    rst_n = 0;
    req = '0;
    backend_ready = 1;
    backend_resp_valid = 0;
    store_complete = 0;
    rs_load_complete = 0;
    store_pending = 0;
    log_clusters = num_cluster_t'($clog2(clusters));
    cluster_id = '0;
    repeat (2) @(negedge clk);
    rst_n = 1;
    // Exercise the upper CSR bits wherever the architectural VLMAX permits it.
    start_index = clusters > 2 ? 2*VLEN+3 : 5;
    first_dest_reg = 16 + start_index / (VLENB * clusters);
    configure(4*clusters, EW8);
    // Seed the first register touched by VID in packed mask layout with vlm.v.
    req.insn = (32'b1 << 25) | (32'hb << 20) | (1 << 15) | (first_dest_reg << 7) | 32'h07;
    req.req_valid = 1;
    @(negedge clk);
    backend_resp_valid = 1;
    @(negedge clk);
    backend_resp_valid = 0;
    req.req_valid = 0;

    configure(start_index+4*clusters+1, EW8);
    req.insn = (32'h008 << 20) | (1 << 15) | (1 << 12) | 32'h73;
    req.rs1 = 64'(start_index);
    req.req_valid = 1;
    @(negedge clk);

    // Masked vid.v v16 at LMUL=8. Nonzero vs2, bad vd alignment and masked
    // vd=v0 are all reserved. A trap must preserve the pending vstart value.
    vid_encoding = (32'h14 << 26) | (17 << 15) | (2 << 12) | 32'h57;
    for (int kind = 0; kind < 3; kind++) begin
      req.insn = vid_encoding | (kind == 0 ? (1 << 20) | (16 << 7) :
        kind == 1 ? (17 << 7) : 0);
      #1;
      if (!resp.req_ready || !resp.resp_valid || !resp.exception.valid ||
          resp.exception.cause != riscv::ILLEGAL_INSTR || resp.exception.tval != 64'(req.insn) ||
          dut.ara_req_valid_d)
        $fatal(1,"VID accepted reserved encoding kind=%0d",kind);
      @(negedge clk);
      if (dut.vstart_q != start_index) $fatal(1,"Illegal VID modified vstart");
    end

    req.insn = vid_encoding | (16 << 7);
    finish_layout_reshuffle(clusters, first_dest_reg, EW8_MASK, EW8);
    if (dut.vstart_q != start_index) $fatal(1,"VID lost vstart during destination reshuffle");
    @(negedge clk);
    if (!backend_valid || resp.req_ready || backend_req.op != VID || !backend_req.use_vd ||
        backend_req.use_vs1 || backend_req.use_vs2 || backend_req.use_vd_op || backend_req.vm ||
        backend_req.emul != LMUL_8 || backend_req.vstart !=
          cluster_local_vl(vlen_cluster_t'(start_index), 4, log_clusters, cluster_id))
      $fatal(1,"Bad VID decode C=%0d",clusters);
    backend_idle = 0;
    repeat (2) begin
      @(negedge clk);
      if (backend_valid || resp.req_ready || dut.vstart_q != start_index)
        $fatal(1,"VID reissued or retired before writeback");
    end
    backend_idle = 1;
    #1;
    if (!resp.req_ready || !resp.resp_valid || resp.exception.valid) $fatal(1,"VID did not retire");
    @(negedge clk);
    req.req_valid = 0;
    if (dut.vstart_q != 0) $fatal(1,"VID did not clear vstart");
    $display("PASS vid dispatcher: C=%0d decode and restart",clusters);
  endtask

  task automatic check_register_moves(input int clusters);
    rst_n = 0;
    req = '0;
    backend_ready = 1;
    backend_resp_valid = 0;
    backend_resp = '0;
    log_clusters = num_cluster_t'($clog2(clusters));
    cluster_id = '0;
    repeat (2) @(negedge clk);
    rst_n = 1;
    configure(0, EW64);
    // vmv.x.s x5, v8 must read one element even at VL=0.
    req.insn = (32'h10 << 26) | (1 << 25) | (8 << 20) | (2 << 12) | (5 << 7) | 32'h57;
    req.req_valid = 1;
    @(negedge clk);
    if (!backend_valid || backend_req.op != VMVXS || backend_req.vl != 1 || resp.req_ready)
      $fatal(1,"VMVXS did not read element zero at VL=0");
    backend_resp.resp = 64'h1234_abcd_5678_ef01;
    backend_resp_valid = 1;
    #1;
    if (!resp.req_ready || !resp.resp_valid || resp.result != backend_resp.resp)
      $fatal(1,"VMVXS did not return the backend scalar");
    @(negedge clk);
    req.req_valid = 0;
    backend_resp_valid = 0;
    backend_resp = '0;

    for (int c = 0; c < 2; c++) begin
      cluster_id = id_cluster_t'(c);
      configure(4*clusters+1, EW64);
      for (int fp = 0; fp < 2; fp++) begin
        req.insn = (32'h10 << 26) | (1 << 25) | (1 << 15) |
          (32'(fp == 0 ? OPMVX : OPFVF) << 12) | (16 << 7) | 32'h57;
        req.req_valid = 1;
        #1;
        if (!resp.req_ready || resp.exception.valid || dut.ara_req_valid_d != (c == 0) ||
            (c == 0 && (dut.ara_req_d.vl != 1 || dut.ara_req_d.emul != LMUL_1)))
          $fatal(1,"Scalar insert issued on the wrong cluster or targeted a register group");
        @(negedge clk);
        req.req_valid = 0;
        @(negedge clk);
      end

      // vmv2r.v v16, v8 with VL=0 and a start in the second cluster round.
      configure(0, EW64);
      req.insn = (32'h008 << 20) | (1 << 15) | (1 << 12) | 32'h73;
      req.rs1 = 64'(4*clusters+1);
      req.req_valid = 1;
      @(negedge clk);
      req.insn = (32'h27 << 26) | (1 << 25) | (8 << 20) | (1 << 15) |
        (3 << 12) | (16 << 7) | 32'h57;
      #1;
      if (resp.exception.valid || !dut.ara_req_valid_d || dut.ara_req_d.op != VMVNR ||
          dut.ara_req_d.vl != VLEN/32 || dut.ara_req_d.vl_cluster != clusters * VLEN/32 ||
          dut.ara_req_d.vstart != (c == 0 ? 5 : 4))
        $fatal(1,"Whole move lost its effective length or cluster-local start");
      @(negedge clk);
      @(negedge clk);
      #1;
      if (!resp.req_ready || !resp.resp_valid) $fatal(1,"Whole move did not retire");
      @(negedge clk);
      req.req_valid = 0;
      if (dut.vstart_q != 0) $fatal(1,"Whole move did not clear vstart");
    end
    $display("PASS register move decode: C=%0d",clusters);
  endtask

  task automatic check_address_exception();
    rst_n = 0;
    req = '0;
    backend_resp_valid = 0;
    log_clusters = num_cluster_t'(1);
    cluster_id = '0;
    repeat (2) @(negedge clk);
    rst_n = 1;
    configure(8, EW8);

    req.insn = vle(EW8);
    req.trans_id = 1;
    req.req_valid = 1;
    @(posedge clk);
    @(negedge clk);
    backend_resp.exception = '{valid: 1, cause: riscv::LD_ADDR_MISALIGNED,
                               tval: 64'h8000_0103, default: '0};
    backend_resp.exception_vstart = 3;
    backend_resp_valid = 1;
    #1;
    if (!resp.req_ready || !resp.resp_valid || resp.exception != backend_resp.exception ||
        resp.trans_id != req.trans_id || dut.ara_req_valid_d)
      $fatal(1, "CVA6 response lost the address exception or transaction ID");
    @(posedge clk);
    @(negedge clk);
    if (dut.vstart_q != 3) $fatal(1, "Address exception did not update vstart");
    req = '0;
    backend_resp = '0;
    backend_resp_valid = 0;
  endtask

  initial begin
    int cases;
    int lengths[13];
    cases = 0;
    req = '0;
    backend_resp_valid = 0;
    log_clusters = '0;
    cluster_id = '0;
    check_case(2, 0, EW64, 127);
    check_float_scalar_move();
    check_mask_tag_is_not_sew();
    check_address_exception();
    cases += 4;
    for (int clusters = 2; clusters <= 16; clusters *= 2) begin
      check_register_moves(clusters);
      check_iota(clusters);
      check_vid(clusters);
      check_aliased_width_reshuffle(clusters);
      check_scalar_phases(clusters, 0, 17);
      check_scalar_phases(clusters, 1, 17);
      check_scalar_phases(clusters, 1, 64'h7fff_ffff_ffff_ffff);
      for (int kind = 1; kind <= 3; kind++) begin
        check_prefix_phases(clusters, 5, kind);
        check_prefix_phases(clusters, 64'h7fff_ffff_ffff_ffff, kind, 1);
        check_prefix_phases(clusters, 0, kind, 0, 0);
        for (int scenario = 0; scenario < 3; scenario++)
          check_prefix_illegal(clusters, scenario, kind);
      end
      cases += 22;
      for (int ew = 0; ew < 4; ew++) begin
        lengths = '{1, 3, 4, 5, 4*clusters-1, 4*clusters, 4*clusters+1,
                    (VLENB >> ew)*clusters-1, (VLENB >> ew)*clusters,
                    (VLENB >> ew)*clusters+1, 127, 254, 255};
        foreach (lengths[v]) begin
          for (int c = 0; c < clusters; c++) begin
            check_case(clusters, c, vew_e'(ew), lengths[v]);
            cases++;
          end
        end
      end
      for (int c = 0; c < clusters; c++) begin
        check_mask_transfer(clusters, c, 0);
        check_mask_transfer(clusters, c, 1);
        check_layout_round_trip(clusters, c);
        check_layout_round_trip(clusters, c, 1);
        for (int kind = 1; kind <= 3; kind++)
          check_layout_round_trip(clusters, c, 1, kind);
        cases += 7;
      end
      // Equal byte widths still need a distribution change. Include inactive
      // clusters and hold an older store before entering and leaving mask layout.
      for (int edge_cluster = 0; edge_cluster < 2; edge_cluster++) begin
        int c;
        c = edge_cluster == 0 ? 0 : clusters - 1;
        check_layout_round_trip(clusters, c, 0, 0, EW8, EW8, 1);
        check_layout_round_trip(clusters, c, 1, 0, EW8, EW8, 1);
        for (int kind = 1; kind <= 3; kind++)
          check_layout_round_trip(clusters, c, 1, kind, EW8, EW8, 1);
        check_slide_mask_layout(clusters, c, 0);
        check_slide_mask_layout(clusters, c, 1);
        cases += 7;
      end
      $display("RESHUFFLE DISPATCHER PASS C=%0d", clusters);
    end
    $display("RESHUFFLE DISPATCHER REGRESSION PASS (%0d cases)", cases);
    done = 1;
  end

  initial begin
    #1000000;
    $fatal(1, "Reshuffle dispatcher regression timed out");
  end
endmodule

module ara_dispatcher_runtime_case(output logic done = 0);
  import ara_pkg::*;
  import rvv_pkg::*;
  import ara_dispatcher_tb_pkg::*;
  localparam int Lanes = 4;
  logic clk = 0, rst_n = 0;
  always #5 clk = ~clk;
  num_cluster_t log_clusters;
  id_cluster_t cluster_id;
  accelerator_req_t req;
  accelerator_resp_t resp;
  ara_req_t backend_req;
  logic backend_valid;

  ara_dispatcher #(
    .NrLanes(Lanes), .CVA6Cfg(CVA6Cfg),
    .accelerator_req_t(accelerator_req_t), .accelerator_resp_t(accelerator_resp_t),
    .ara_req_t(ara_req_t), .ara_resp_t(ara_resp_t)
  ) dut (
    .clk_i(clk), .rst_ni(rst_n), .num_clusters_i(log_clusters),
    .cluster_id_i(cluster_id), .acc_req_i(req), .acc_resp_o(resp),
    .ara_req_o(backend_req), .ara_req_valid_o(backend_valid),
    .ara_req_ready_i(1'b1), .ara_resp_i('0), .ara_resp_valid_i(1'b0),
    .ara_idle_i(1'b1), .fflags_ex_i('0), .fflags_ex_valid_i('0),
    .vxsat_flag_i('0), .alu_vxrm_o(), .core_st_pending_o(),
    .load_complete_i(1'b0), .store_complete_i(1'b0),
    .rs_load_complete_i(1'b0), .store_pending_i(1'b0)
  );

  // Element-wise reference independent of the shift/mask implementation.
  function automatic int local_elements(input int total, input int clusters, input int id);
    int count;
    count = 0;
    for (int e = 0; e < total; e++)
      if ((e / Lanes) % clusters == id) count++;
    return count;
  endfunction

  task automatic check_helpers(input int clusters, input vew_e width);
    pe_req_t insn;
    int lengths[16], offsets[6];
    int round_elements, word_elements, rows, max_rows, source_start, source_end, expected;
    round_elements = Lanes * clusters;
    word_elements = round_elements * (ELENB >> width);
    lengths = '{1, 3, 4, 5, round_elements-1, round_elements, round_elements+1,
                127, 128, 129, 191, 192, 193, 254, 255, 2*round_elements+1};
    offsets = '{0, 1, word_elements-1, word_elements, word_elements+1, 2*word_elements+3};
    foreach (lengths[v]) begin
      for (int id = 0; id < clusters; id++) begin
        expected = local_elements(lengths[v], clusters, id);
        if (cluster_local_vl(vlen_cluster_t'(lengths[v]), Lanes, log_clusters,
                             id_cluster_t'(id)) != expected)
          $fatal(1, "Local VL mismatch C=%0d id=%0d VL=%0d", clusters, id, lengths[v]);
      end
      foreach (offsets[s]) begin
        insn = '0;
        insn.op = VSLIDEDOWN;
        insn.vtype.vsew = width;
        insn.vtype.vlmul = LMUL_1;
        insn.eew_vs2 = width;
        insn.vl_cluster = vlen_cluster_t'(lengths[v]);
        insn.slide_offset = vlen_cluster_t'(offsets[s]);
        if (slide_word_shift(width, Lanes, log_clusters) != $clog2(word_elements))
          $fatal(1, "Slide row size mismatch C=%0d EW=%0d", clusters, width);
        rows = (lengths[v] + word_elements - 1) / word_elements;
        max_rows = VLENB / (Lanes * ELENB);
        source_start = offsets[s] / word_elements;
        source_end = source_start + rows + int'(offsets[s] % word_elements != 0);
        expected = (source_end < max_rows ? source_end : max_rows) - source_start;
        if (slide_source_rows(insn, Lanes, log_clusters) != expected)
          $fatal(1, "Slidedown source bounds mismatch C=%0d EW=%0d", clusters, width);
        if (offsets[s] < lengths[v]) begin
          insn.op = VSLIDEUP;
          if (slide_source_rows(insn, Lanes, log_clusters) != rows - source_start)
            $fatal(1, "Slideup source bounds mismatch C=%0d EW=%0d", clusters, width);
        end
      end
    end
  endtask

  task automatic check_decode(input int clusters, input int id, input vew_e width);
    int word_elements, total;
    word_elements = Lanes * clusters * (ELENB >> width);
    total = 2 * word_elements + 5;
    @(negedge clk);
    rst_n = 0;
    req = '0;
    cluster_id = id_cluster_t'(id);
    repeat (2) @(negedge clk);
    rst_n = 1;
    // vsetvli x5, x1, e<width>, m8, ta, ma.
    req.insn = ((32'hc3 | (32'(width) << 3)) << 20) |
                     (1 << 15) | (7 << 12) | (5 << 7) | 32'h57;
    req.rs1 = elen_t'(total);
    req.req_valid = 1;
    req.resp_ready = 1;
    #1;
    if (!resp.req_ready || resp.exception.valid || resp.result != elen_t'(total))
      $fatal(1, "Runtime configuration rejected C=%0d EW=%0d", clusters, width);
    @(posedge clk);
    @(negedge clk);
    // vslideup.vx v8, v16, x1: aligned m8 groups, offset by one row plus three elements.
    req.insn = (14 << 26) | (1 << 25) | (16 << 20) |
                     (1 << 15) | (4 << 12) | (8 << 7) | 32'h57;
    req.rs1 = elen_t'(word_elements + 3);
    #1;
    if (resp.exception.valid || !resp.req_ready)
      $fatal(1, "Decoded slide mismatch C=%0d EW=%0d error=%0b", clusters, width, resp.exception.valid);
    @(posedge clk);
    #1;
    if (!backend_valid || backend_req.op != VSLIDEUP ||
        backend_req.slide_offset != vlen_cluster_t'(word_elements + 3) ||
        !backend_req.direct_slide || backend_req.stride != 0 || backend_req.vs2 != 16 ||
        backend_req.vl != local_elements(total, clusters, id))
      $fatal(1, "Backend slide metadata mismatch C=%0d id=%0d EW=%0d", clusters, id, width);
    @(negedge clk);
    req.req_valid = 0;
    @(posedge clk);
    #1;
    if (backend_valid)
      $fatal(1, "Slide generated a second backend request C=%0d id=%0d EW=%0d", clusters, id, width);
  endtask

  initial begin
    // Nonmonotonic order catches state or elaboration tied to an earlier count.
    automatic int encodings[6] = '{4, 0, 3, 1, 5, 2};
    req = '0;
    cluster_id = '0;
    log_clusters = '0;
    foreach (encodings[c]) begin
      int clusters;
      clusters = 1 << encodings[c];
      log_clusters = num_cluster_t'(encodings[c]);
      for (int ew = 0; ew < 4; ew++) begin
        check_helpers(clusters, vew_e'(ew));
        check_decode(clusters, 0, vew_e'(ew));
        check_decode(clusters, clusters-1, vew_e'(ew));
      end
      $display("PASS runtime clusters: C=%0d all element widths and tails", clusters);
    end
    $display("RUNTIME CLUSTERS PASS");
    done = 1;
  end

  initial begin
    #1000000;
    $fatal(1, "Runtime cluster regression timed out");
  end
endmodule

module ara_dispatcher_tb;
  logic reshuffle_done, runtime_done;
  ara_dispatcher_reshuffle_case reshuffles(reshuffle_done);
  ara_dispatcher_runtime_case runtime_configs(runtime_done);
  initial begin
    wait (reshuffle_done && runtime_done);
    $display("ARA DISPATCHER REGRESSION PASS");
    $finish;
  end
  initial begin
    #1000000;
    $fatal(1, "ara_dispatcher regression timed out");
  end
endmodule
