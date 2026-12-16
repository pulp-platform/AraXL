// Copyright 2026 ETH Zurich and University of Bologna.
// Solderpad Hardware License, Version 0.51, see LICENSE for details.
// SPDX-License-Identifier: SHL-0.51

module sldu_tb;
  import ara_pkg::*;
  import rvv_pkg::*;
  localparam int L = 4;
  localparam int MaxClusters = 16;
  int cluster_count;
  num_cluster_t log_clusters;
  logic clk = 0, rst_n = 0;
  always #5 clk = ~clk;
  pe_req_t req;
  logic [MaxClusters-1:0] req_valid, req_ready, red_done, broadcast_valid;
  logic [MaxClusters-1:0] ring_valid, ring_ready, ring_in_valid, ring_in_ready;
  remote_data_t [MaxClusters-1:0] ring_out, ring_in, packet_data;
  logic [MaxClusters-1:0] packet_valid;
  elen_t [MaxClusters-1:0] scalar;
  logic [MaxClusters-1:0][L-1:0] red_valid, operand_ready, grants, input_valid;
  logic [MaxClusters-1:0][NrVInsn-1:0] running;
  pe_resp_t [MaxClusters-1:0] resp;
  elen_t [L-1:0] operands;
  logic [MaxClusters-1:0] completed;
  logic sync, sync_q;
  int active, cycle;

  for (genvar c=0; c<MaxClusters; c++) begin: clusters
    sldu #(.NrLanes(L), .vaddr_t(logic [9:0])) dut (
      .clk_i(clk), .rst_ni(rst_n && c < cluster_count), .cluster_id_i(id_cluster_t'(c)),
      .num_clusters_i(log_clusters), .pe_req_i(req),
      .pe_req_valid_i(req_valid[c]), .pe_req_ready_o(req_ready[c]),
      .pe_vinsn_running_i(running[c]), .pe_resp_o(resp[c]),
      .sldu_operand_i(operands), .sldu_operand_target_fu_i('0),
      .sldu_operand_queue_valid_i('0), .sldu_red_operand_valid_i(input_valid[c]),
      .sldu_operand_ready_o(operand_ready[c]), .sldu_result_req_o(),
      .sldu_result_id_o(), .sldu_result_addr_o(), .sldu_result_wdata_o(),
      .sldu_result_be_o(), .sldu_result_gnt_i(grants[c]),
      .sldu_result_final_gnt_i(grants[c]), .sldu_issue_mux_sel_o(),
      .sldu_commit_mux_sel_o(), .sldu_red_valid_o(red_valid[c]),
      .sldu_red_pending_o(), .sldu_red_completed_o(red_done[c]),
      .sldu_completed_sync_i(sync_q), .mask_i('1), .mask_valid_i('0),
      .mask_ready_o(), .sldu_ring_o(ring_out[c]),
      .sldu_ring_valid_o(ring_valid[c]), .sldu_ring_ready_i(ring_ready[c]),
      .sldu_ring_i(ring_in[c]), .sldu_ring_valid_i(ring_in_valid[c]),
      .sldu_ring_ready_o(ring_in_ready[c]), .vfirst_idx_o(scalar[c]),
      .broadcast_valid_o(broadcast_valid[c]));
    always @(posedge clk)
      if (rst_n && c < cluster_count && broadcast_valid[c] && (|operand_ready[c] || |red_valid[c]))
        $fatal(1,"Broadcast consumed a lane operand or returned an ALU packet C=%0d c=%0d",cluster_count,c);
  end

  always_comb begin
    ring_in = packet_data; ring_in_valid = packet_valid; ring_ready = '0;
    grants = '0;
    // One registered packet per destination models the ring's pipeline cuts.
    for (int dst=0; dst<cluster_count; dst++) begin
      bit selected;
      selected = 0;
      for (int src=0; src<cluster_count; src++)
        if (!selected && !packet_valid[dst] && ring_valid[src] &&
            ring_out[src].dst_cluster == dst && cycle%7 >= 3) begin
          ring_ready[src] = 1;
          selected = 1;
        end
    end
    for (int c=0; c<cluster_count; c++)
      for (int lane=0; lane<L; lane++) grants[c][lane] = cycle%5 != lane;
    sync = 1;
    for (int c=0; c<active; c++) sync &= completed[c] | red_done[c];
  end
  always @(posedge clk) begin
    if (!rst_n) begin
      cycle <= 0; completed <= '0; sync_q <= 0; running <= '0; input_valid <= '0; packet_valid <= '0; packet_data <= '0;
    end else begin
      cycle <= cycle+1;
      for (int c=0; c<cluster_count; c++) begin
        if (packet_valid[c] && ring_in_ready[c]) packet_valid[c] <= 0;
        if (ring_valid[c] && ring_ready[c]) begin
          packet_valid[ring_out[c].dst_cluster] <= 1;
          packet_data[ring_out[c].dst_cluster] <= ring_out[c];
        end
      end
      sync_q <= sync;
      completed <= sync ? '0 : completed | red_done;
      for (int c=0; c<cluster_count; c++) begin
        running[c] <= (running[c] | (req_valid[c] && req_ready[c] ? NrVInsn'(1) : '0)) & ~resp[c].vinsn_done;
        for (int lane=0; lane<L; lane++) begin
          if (req_valid[c] && req_ready[c]) input_valid[c][lane] <= 1;
          else if (red_done[c]) input_valid[c][lane] <= c != 0 && !broadcast_valid[c];
          else if (operand_ready[c][lane]) input_valid[c][lane] <= 0;
          else if (red_valid[c][lane] && grants[c][lane]) input_valid[c][lane] <= 1;
        end
      end
    end
  end

  task automatic run_case(int participants, elen_t value);
    int finishes[MaxClusters], sends;
    bit finished, held[MaxClusters];
    remote_data_t saved[MaxClusters];
    finishes = '{default:0}; held = '{default:0}; sends=0;
    active = participants;
    operands = {L{value}};
    @(negedge clk);
    req = '0;
    req.op = VREDMIN;
    req.vfu = VFU_Alu;
    req.vm = 1;
    req.broadcast = 1;
    req.is_mask_instr = 1;
    req.vl = L;
    req.vl_cluster = vlen_cluster_t'(L*active);
    req.vtype.vsew = EW64;
    req_valid = MaxClusters'((1<<active)-1);
    @(posedge clk);
    if ((req_ready & req_valid) != req_valid) $fatal(1,"SLDU not ready between broadcasts");
    @(negedge clk); req_valid = '0;
    for (int elapsed=0; elapsed<2000; elapsed++) begin
      @(posedge clk);
      finished=1;
      for (int c=0; c<cluster_count; c++) begin
        if (held[c] && (!ring_valid[c] || ring_out[c] !== saved[c]))
          $fatal(1,"Ring packet changed under backpressure C=%0d c=%0d",cluster_count,c);
        held[c] = ring_valid[c] && !ring_ready[c]; saved[c] = ring_out[c];
        if (broadcast_valid[c] && ring_valid[c] && ring_ready[c]) sends++;
        if (red_done[c] && broadcast_valid[c]) begin
          finishes[c]++;
          if (scalar[c] != (value == 64'h7fff_ffff_ffff_ffff ? 64'hffff_ffff_ffff_ffff : value))
            $fatal(1,"Broadcast scalar mismatch C=%0d active=%0d c=%0d got=%h",cluster_count,active,c,scalar[c]);
        end
        if (c<active) finished &= finishes[c] == 1;
      end
      @(negedge clk);
      if (finished) break;
    end
    if (!finished || sends != active-1)
      $fatal(1,"Broadcast timeout or packet loss C=%0d active=%0d sends=%0d",cluster_count,active,sends);
    repeat(8) @(negedge clk);
  endtask
  initial begin
    // Keep the full ring available and reset it before changing its active
    // size. SLDU takes the configured cluster count at runtime.
    for (int encoding = 1; encoding <= $clog2(MaxClusters); encoding++) begin
      @(negedge clk);
      rst_n = 0;
      req = '0;
      req_valid = '0;
      operands = '0;
      log_clusters = num_cluster_t'(encoding);
      cluster_count = 1 << encoding;
      active = cluster_count;
      repeat (3) @(negedge clk);
      rst_n = 1;
      for (int count = 2; count <= cluster_count; count++) begin
        run_case(count, 17);
        run_case(count, 64'h7fff_ffff_ffff_ffff);
      end
      $display("PASS prefix broadcasts: C=%0d cases=%0d", cluster_count, 2*(cluster_count-1));
    end
    $display("SLDU REGRESSION PASS");
    $finish;
  end

  initial begin
    #1000000;
    $fatal(1, "sldu regression timed out");
  end
endmodule
