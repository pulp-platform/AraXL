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
  remote_data_t [MaxClusters-1:0] ring_out, ring_in, packet_data, packet_data_d;
  logic [MaxClusters-1:0] packet_valid, packet_valid_d;
  iota_carry_t [MaxClusters-1:0] iota_tx;
  vlen_cluster_t [MaxClusters-1:0] iota_rx;
  logic [MaxClusters-1:0] iota_tx_valid = '0, iota_rx_ready = '0;
  logic [MaxClusters-1:0] iota_tx_ready, iota_rx_valid;
  elen_t [MaxClusters-1:0] scalar;
  logic [MaxClusters-1:0][L-1:0] red_valid, operand_ready, grants, input_valid;
  logic [MaxClusters-1:0][NrVInsn-1:0] running;
  pe_resp_t [MaxClusters-1:0] resp;
  elen_t [L-1:0] operands;
  logic [MaxClusters-1:0] completed;
  logic sync, sync_q;
  int active, cycle;

  typedef logic [L-1:0][ELENB-1:0] lane_be_t;
  typedef logic [L-1:0][9:0] lane_addr_t;
  logic direct_mode = 0, row_ack;
  logic [MaxClusters-1:0] row_phase, mask_ready;
  logic [MaxClusters-1:0][L-1:0] slide_valid, write_valid, write_final;
  elen_t [MaxClusters-1:0][L-1:0] slide_operand, write_data;
  lane_be_t [MaxClusters-1:0] slide_mask, write_be;
  lane_addr_t [MaxClusters-1:0] write_addr;
  int source_row[MaxClusters][L], mask_row[MaxClusters], direct_cycle;

  for (genvar c=0; c<MaxClusters; c++) begin: clusters
    pe_req_t local_req;
    logic [L-1:0] mask_valid;
    target_fu_e [L-1:0] targets;
    assign targets = {L{ALU_SLDU}};

    always_comb begin
      local_req = req;
      if (direct_mode) begin
        local_req.vl = cluster_local_vl(req.vl_cluster, L, log_clusters, id_cluster_t'(c));
        local_req.vstart = cluster_local_vl(vlen_cluster_t'(req.vstart), L,
                                            log_clusters, id_cluster_t'(c));
      end
      mask_valid = {L{direct_mode && direct_cycle >= 26 && mask_row[c] * L < local_req.vl}};
      for (int lane=0; lane<L; lane++) begin
        slide_operand[c][lane] = 1 +
          ((source_row[c][lane] + int'(req.op == VSLIDEDOWN)) * cluster_count + c) * L + lane;
        // Delay the last cluster's last operand in every row.
        slide_valid[c][lane] = direct_mode && source_row[c][lane] < 4 &&
          (c != cluster_count-1 || lane != L-1 || direct_cycle >= (source_row[c][lane] + 1) * 12);
        slide_mask[c][lane] = {ELENB{((mask_row[c] * cluster_count + c) * L + lane) % 3 != 1}};
      end
    end

    sldu #(.NrLanes(L), .vaddr_t(logic [9:0])) dut (
      .clk_i(clk), .rst_ni(rst_n && c < cluster_count), .cluster_id_i(id_cluster_t'(c)),
      .num_clusters_i(log_clusters), .pe_req_i(local_req),
      .pe_req_valid_i(req_valid[c]), .pe_req_ready_o(req_ready[c]), .idle_o(),
      .pe_vinsn_running_i(running[c]), .pe_resp_o(resp[c]),
      .sldu_operand_i(direct_mode ? slide_operand[c] : operands), .sldu_operand_target_fu_i(targets),
      .sldu_operand_queue_valid_i(slide_valid[c]), .sldu_red_operand_valid_i(input_valid[c] & {L{!direct_mode}}),
      .sldu_operand_ready_o(operand_ready[c]), .sldu_result_req_o(write_valid[c]),
      .sldu_result_id_o(), .sldu_result_addr_o(write_addr[c]), .sldu_result_wdata_o(write_data[c]),
      .sldu_result_be_o(write_be[c]), .sldu_result_gnt_i(grants[c]),
      .sldu_result_final_gnt_i(direct_mode ? write_final[c] : grants[c]), .sldu_issue_mux_sel_o(),
      .sldu_commit_mux_sel_o(), .sldu_red_valid_o(red_valid[c]),
      .sldu_red_pending_o(), .sldu_red_completed_o(red_done[c]),
      .sldu_completed_sync_i(sync_q), .slide_phase_o(row_phase[c]), .slide_phase_ack_i(row_ack),
      .mask_i(slide_mask[c]), .mask_valid_i(mask_valid),
      .mask_ready_o(mask_ready[c]), .sldu_ring_o(ring_out[c]),
      .sldu_ring_valid_o(ring_valid[c]), .sldu_ring_ready_i(ring_ready[c]),
      .sldu_ring_i(ring_in[c]), .sldu_ring_valid_i(ring_in_valid[c]),
      .sldu_ring_ready_o(ring_in_ready[c]), .vfirst_idx_o(scalar[c]),
      .iota_tx_i(iota_tx[c]), .iota_tx_valid_i(iota_tx_valid[c]), .iota_tx_ready_o(iota_tx_ready[c]),
      .iota_rx_o(iota_rx[c]), .iota_rx_valid_o(iota_rx_valid[c]), .iota_rx_ready_i(iota_rx_ready[c]),
      .broadcast_valid_o(broadcast_valid[c]));
    always @(posedge clk)
      if (rst_n && c < cluster_count && broadcast_valid[c] && (|operand_ready[c] || |red_valid[c]))
        $fatal(1,"Broadcast consumed a lane operand or returned an ALU packet C=%0d c=%0d",cluster_count,c);
  end

  always_comb begin
    ring_in = packet_data; ring_in_valid = packet_valid; ring_ready = '0;
    grants = '0;
    packet_valid_d = packet_valid & ~ring_in_ready;
    packet_data_d = packet_data;
    // One registered packet per destination models the ring's pipeline cuts.
    for (int dst=0; dst<cluster_count; dst++) begin
      bit selected;
      selected = 0;
      for (int src=0; src<cluster_count; src++)
        if (!selected && !packet_valid[dst] && ring_valid[src] &&
            ring_out[src].dst_cluster == dst && cycle%7 >= 3) begin
          ring_ready[src] = 1;
          packet_valid_d[dst] = 1;
          packet_data_d[dst] = ring_out[src];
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
      packet_valid <= packet_valid_d;
      packet_data <= packet_data_d;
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

  always @(posedge clk) begin
    if (!rst_n) row_ack <= 0;
    else if (row_phase == MaxClusters'((1<<cluster_count)-1)) row_ack <= 1;
    else if (row_phase == '0) row_ack <= 0;

    direct_cycle <= !rst_n || !direct_mode ? 0 : direct_cycle + 1;
    write_final <= rst_n && direct_mode ? write_valid & grants : '0;
    for (int c=0; c<MaxClusters; c++) begin
      if (!rst_n || !direct_mode) begin
        mask_row[c] <= 0;
        for (int lane=0; lane<L; lane++) source_row[c][lane] <= 0;
      end else begin
        if (mask_ready[c]) mask_row[c] <= mask_row[c] + 1;
        for (int lane=0; lane<L; lane++) begin
          if (operand_ready[c][lane]) source_row[c][lane] <= source_row[c][lane] + 1;
        end
      end
    end
  end

  task automatic run_direct(bit down);
    int row[MaxClusters][L];
    remote_data_t [MaxClusters-1:0] saved;
    logic [MaxClusters-1:0] finished, held, participants;
    int round_elements, vl, stride, restart;
    row = '{default:'{default:0}};
    finished = '0;
    held = '0;
    participants = MaxClusters'((1<<cluster_count)-1);
    round_elements = L * cluster_count;
    vl = 2 * round_elements + 3;
    stride = down ? round_elements + 3 : 1;
    restart = L + 1;
    @(negedge clk);
    direct_mode = 1;
    active = cluster_count;
    req = '0;
    req.op = down ? VSLIDEDOWN : VSLIDEUP;
    req.vfu = VFU_SlideUnit;
    req.direct_slide = 1;
    req.vtype.vsew = EW64;
    req.vl_cluster = vlen_cluster_t'(vl);
    req.slide_offset = vlen_cluster_t'(stride);
    req.vstart = vlen_t'(restart);
    req.vd = 8;
    // Let the initial barrier wait for the last cluster to accept its request.
    req_valid = participants >> 1;
    repeat (4) @(negedge clk);
    req_valid = participants & ~(participants >> 1);
    @(negedge clk);
    req_valid = '0;
    for (int elapsed=0; elapsed<1500 && finished != participants; elapsed++) begin
      @(posedge clk);
      for (int c=0; c<cluster_count; c++) begin
        if (held[c] && (!ring_valid[c] || ring_out[c] !== saved[c]))
          $fatal(1, "Slide packet changed under backpressure C=%0d c=%0d", cluster_count, c);
        if (resp[c].vinsn_done[0]) begin
          if (finished[c]) $fatal(1, "Streaming slide completed twice C=%0d c=%0d", cluster_count, c);
          finished[c] = 1;
        end
        for (int lane=0; lane<L; lane++) begin
          if (write_valid[c][lane] && grants[c][lane]) begin
            int index;
            bit enable;
            index = (row[c][lane] * cluster_count + c) * L + lane;
            enable = index >= restart && index < vl && index % 3 != 1 &&
                     (down || index >= stride);
            if (write_addr[c][lane] != vaddr(req.vd, L) + row[c][lane] ||
                write_be[c][lane] != {ELENB{enable}} ||
                (enable && write_data[c][lane] != elen_t'(1 + index + (down ? stride : -stride))))
              $fatal(1, "Slide C=%0d down=%0b element=%0d: address=%h BE=%h enabled=%b data=%h expected=%h",
                     cluster_count, down, index, write_addr[c][lane], write_be[c][lane],
                     enable, write_data[c][lane], elen_t'(1 + index + (down ? stride : -stride)));
            row[c][lane]++;
          end
        end
      end
      held = ring_valid & ~ring_ready;
      saved = ring_out;
      @(negedge clk);
    end
    if (finished != participants)
      $fatal(1, "Streaming slide timed out C=%0d down=%0b", cluster_count, down);
    for (int c=0; c<cluster_count; c++) begin
      if (mask_row[c] != (c == 0 ? 3 : 2))
        $fatal(1, "Streaming slide mask beat count C=%0d c=%0d", cluster_count, c);
      for (int lane=0; lane<L; lane++)
        if (source_row[c][lane] != (down ? 4 : 3) || row[c][lane] != (c == 0 ? 3 : 2))
          $fatal(1, "Streaming slide word count C=%0d c=%0d lane=%0d down=%0b",
                 cluster_count, c, lane, down);
    end
    direct_mode = 0;
    repeat (4) @(negedge clk);
  endtask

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

  task automatic run_iota_ring;
    remote_data_t [MaxClusters-1:0] saved;
    logic [MaxClusters-1:0] held, expected, accepted;
    held = '0;
    expected = MaxClusters'((1<<cluster_count)-1);
    @(negedge clk);
    for (int c=0; c<cluster_count; c++)
      iota_tx[c] = '{count: vlen_cluster_t'(257+c), dst_cluster: id_cluster_t'((c+1)%cluster_count)};
    iota_tx_valid = expected;
    for (int elapsed=0; elapsed<40; elapsed++) begin
      @(posedge clk);
      for (int c=0; c<cluster_count; c++) begin
        if (held[c] && (!ring_valid[c] || ring_out[c] !== saved[c]))
          $fatal(1,"Iota ring packet changed under backpressure");
        if (iota_tx_valid[c] && iota_tx_ready[c] &&
            (!ring_valid[c] || !ring_ready[c] || !ring_out[c].is_iota ||
             ring_out[c].data != 257+c || ring_out[c].dst_cluster != (c+1)%cluster_count))
          $fatal(1,"Iota transmit handshake did not send the expected packet");
      end
      held = ring_valid & ~ring_ready;
      saved = ring_out;
      accepted = iota_tx_valid & iota_tx_ready;
      @(negedge clk);
      iota_tx_valid &= ~accepted;
      if (iota_rx_valid == expected) break;
    end
    repeat (3) begin
      @(posedge clk);
      if (iota_rx_valid != expected || |(ring_in_ready & expected) || |red_done)
        $fatal(1,"Iota ring stalled C=%0d received=%h expected=%h ready=%h reductions=%h",
          cluster_count,iota_rx_valid,expected,ring_in_ready,red_done);
      for (int c=0; c<cluster_count; c++)
        if (iota_rx[c] != 257+(c+cluster_count-1)%cluster_count)
          $fatal(1,"Wrong iota count or destination C=%0d c=%0d",cluster_count,c);
    end
    @(negedge clk);
    iota_rx_ready = expected;
    @(negedge clk);
    if (|iota_rx_valid || |iota_tx_valid) $fatal(1,"Iota lost or duplicated a carry");
    iota_rx_ready = '0;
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
      run_iota_ring();
      $display("PASS iota ring: C=%0d carries=%0d", cluster_count, cluster_count);
      run_direct(0);
      run_direct(1);
      $display("PASS streaming slides: C=%0d cases=2", cluster_count);
    end
    $display("SLDU REGRESSION PASS");
    $finish;
  end

  initial begin
    #1000000;
    $fatal(1, "sldu regression timed out");
  end
endmodule
