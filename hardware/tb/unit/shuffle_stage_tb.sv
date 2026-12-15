// Copyright 2026 ETH Zurich and University of Bologna.
// Solderpad Hardware License, Version 0.51, see LICENSE for details.
// SPDX-License-Identifier: SHL-0.51

// Mask transfers and queued store transitions exercise shuffle_stage only.
`include "axi/typedef.svh"
module shuffle_stage_mask_case #(parameter int C = 2)(output logic done);
  import ara_pkg::*;
  import rvv_pkg::*;
  localparam int Lanes = 4;
  typedef logic [63:0] addr_t;
  typedef logic id_t;
  typedef logic user_t;
  typedef logic [127:0] data_t;
  typedef logic [15:0] strb_t;
  `AXI_TYPEDEF_AW_CHAN_T(aw_t, addr_t, id_t, user_t)
  `AXI_TYPEDEF_AR_CHAN_T(ar_t, addr_t, id_t, user_t)
  `AXI_TYPEDEF_W_CHAN_T(w_t, data_t, strb_t, user_t)
  `AXI_TYPEDEF_B_CHAN_T(b_t, id_t, user_t)
  `AXI_TYPEDEF_R_CHAN_T(r_t, data_t, id_t, user_t)
  `AXI_TYPEDEF_REQ_T(req_t, aw_t, w_t, ar_t)
  `AXI_TYPEDEF_RESP_T(resp_t, b_t, r_t)
  logic clk = 0, rst_n;
  always #5 clk = ~clk;
  req_t [C-1:0] req, out_req;
  resp_t [C-1:0] resp, out_resp;
  cluster_metadata_t [C-1:0] ar_meta, aw_meta;
  int lengths[24] = '{1, 3, 4, 5, 7, 8, 9, 15, 16, 17, 31, 32,
                       33, 63, 64, 65, 127, 128, 129, 191, 192, 193, 254, 255};

  shuffle_stage #(.NrLanes(Lanes), .NrClusters(C), .ClusterAxiDataWidth(128),
    .AxiAddrWidth(64), .axi_r_t(r_t), .axi_w_t(w_t),
    .axi_req_t(req_t), .axi_resp_t(resp_t)) dut (
    .clk_i(clk), .rst_ni(rst_n), .aw_metadata_i(aw_meta), .ar_metadata_i(ar_meta),
    .idx_completed_o(), .axi_req_i(req), .axi_req_o(out_req),
    .axi_resp_i(out_resp), .axi_resp_o(resp));

  // Independent reference: count actual elements assigned to each cluster.
  function automatic int local_bits(input int vl, input int cluster);
    int count = 0;
    for (int i = 0; i < vl; i++)
      if ((i / Lanes) % C == cluster) count++;
    return count;
  endfunction
  function automatic bit pattern(input int index);
    return ((index * 13 + index / 3 + 7) % 11) < 5;
  endfunction

  task automatic address(input int vl, input bit store);
    bit [C-1:0] accepted, active, stalled;
    aw_t [C-1:0] held_aw;
    ar_t [C-1:0] held_ar;
    int forwarded, last;
    accepted = '0; active = '0; stalled = '0;
    held_aw = '0; held_ar = '0; forwarded = 0; last = 0;
    @(negedge clk);
    for (int c = 0; c < C; c++) begin
      active[c] = local_bits(vl, c) != 0;
      if (active[c]) last = c;
      // Inactive clusters deliberately present the next instruction's address.
      // It must remain queued while this shared request is consumed.
      if (store) begin
        aw_meta[c] = '{vew:EW8, vl:vlen_cluster_t'((vl + 7) / 8),
                       mask_vl:vlen_cluster_t'(vl), use_eew1:1, op:VSE, default:'0};
        req[c].aw.addr = active[c] ? 64'h80001000 : 64'h80002000;
        if (!active[c]) aw_meta[c].mask_vl = vlen_cluster_t'(vl + 1);
      end else begin
        ar_meta[c] = '{vew:EW8, vl:vlen_cluster_t'((vl + 7) / 8),
                       mask_vl:vlen_cluster_t'(vl), use_eew1:1, op:VLE, default:'0};
        req[c].ar.addr = active[c] ? 64'h80001000 : 64'h80002000;
        if (!active[c]) ar_meta[c].mask_vl = vlen_cluster_t'(vl + 1);
      end
    end
    for (int cycle = 0; cycle < 30; cycle++) begin
      for (int c = 0; c < C; c++) begin
        if (store) begin
          req[c].aw_valid = !accepted[c] && (c != last || cycle >= 3);
          out_resp[c].aw_ready = cycle >= 6;
        end else begin
          req[c].ar_valid = !accepted[c] && (c != last || cycle >= 3);
          out_resp[c].ar_ready = cycle >= 6;
        end
      end
      @(posedge clk);
      for (int c = 0; c < C; c++) begin
        if (stalled[c] && (store ?
            (!out_req[c].aw_valid || out_req[c].aw !== held_aw[c]) :
            (!out_req[c].ar_valid || out_req[c].ar !== held_ar[c])))
          $fatal(1, "C=%0d VL=%0d stalled address changed c=%0d", C, vl, c);
        stalled[c] = store ? (out_req[c].aw_valid && !out_resp[c].aw_ready) :
                             (out_req[c].ar_valid && !out_resp[c].ar_ready);
        held_aw[c] = out_req[c].aw;
        held_ar[c] = out_req[c].ar;
        if (store ? (req[c].aw_valid && resp[c].aw_ready) :
                    (req[c].ar_valid && resp[c].ar_ready)) begin
          if (!active[c] || accepted[c])
            $fatal(1, "C=%0d VL=%0d consumed unrelated/duplicate address c=%0d", C, vl, c);
          accepted[c] = 1;
        end
        if (store ? (out_req[c].aw_valid && out_resp[c].aw_ready) :
                    (out_req[c].ar_valid && out_resp[c].ar_ready)) begin
          if (c != 0 || cycle < 6)
            $fatal(1, "C=%0d VL=%0d premature/redundant shared address", C, vl);
          forwarded++;
        end
      end
      @(negedge clk);
      if ((accepted & active) == active) break;
    end
    if ((accepted & active) != active || forwarded != 1)
      $fatal(1, "C=%0d VL=%0d store=%0d shared address blocked/count=%0d", C, vl, store, forwarded);
    for (int c = 0; c < C; c++) begin
      req[c].ar_valid = 0;
      req[c].aw_valid = 0;
    end
  endtask

  task automatic load_data(input int vl);
    bit [C-1:0] received, stalled;
    r_t [C-1:0] held;
    int memory_beats;
    received = '0; stalled = '0; held = '0; memory_beats = 0;
    for (int c = 0; c < C; c++) begin
      out_resp[c].r_valid = 1;
      out_resp[c].r.last = 1;
      for (int b = 0; b < 128; b++) out_resp[c].r.data[b] = pattern(c * 128 + b);
    end
    for (int cycle = 0; cycle < 50; cycle++) begin
      for (int c = 0; c < C; c++)
        req[c].r_ready = local_bits(vl, c) != 0 && cycle >= (c == 0 ? 10 : 5);
      @(posedge clk);
      for (int c = 0; c < C; c++) begin
        if ((out_resp[c].r_valid && out_req[c].r_ready) !=
            (out_resp[0].r_valid && out_req[0].r_ready))
          $fatal(1, "C=%0d VL=%0d split memory R handshake c=%0d", C, vl, c);
        if (stalled[c] && (!resp[c].r_valid || resp[c].r !== held[c]))
          $fatal(1, "C=%0d VL=%0d stalled R payload changed c=%0d", C, vl, c);
        if (resp[c].r_valid && local_bits(vl, c) == 0)
          $fatal(1, "C=%0d VL=%0d RVALID for inactive cluster %0d", C, vl, c);
        if (resp[c].r_valid && req[c].r_ready) begin
          if (received[c] || !resp[c].r.last)
            $fatal(1, "C=%0d VL=%0d duplicate/non-final R c=%0d", C, vl, c);
          for (int b = 0; b < local_bits(vl, c); b++) begin
            if (resp[c].r.data[b] !== pattern((b / Lanes) * Lanes * C + c * Lanes + b % Lanes))
              $fatal(1, "C=%0d VL=%0d incorrect mask bit %0d c=%0d", C, vl, b, c);
          end
          received[c] = 1;
        end
        stalled[c] = resp[c].r_valid && !req[c].r_ready;
        held[c] = resp[c].r;
      end
      if (out_resp[0].r_valid && out_req[0].r_ready) memory_beats++;
      @(negedge clk);
      if (memory_beats != 0)
        for (int c = 0; c < C; c++) out_resp[c].r_valid = 0;
      if (dut.rd_cnt_q == 0 && memory_beats == 1) break;
    end
    for (int c = 0; c < C; c++)
      if (received[c] != (local_bits(vl, c) != 0))
        $fatal(1, "C=%0d VL=%0d missing R c=%0d", C, vl, c);
    if (memory_beats != 1 || dut.rd_cnt_q != 0)
      $fatal(1, "C=%0d VL=%0d read conservation/tracker failure", C, vl);
  endtask

  task automatic store_data(input int vl);
    bit [C-1:0] accepted, stalled;
    w_t [C-1:0] held;
    int memory_beats;
    accepted = '0; stalled = '0; held = '0; memory_beats = 0;
    for (int c = 0; c < C; c++) begin
      req[c].w = '0;
      req[c].w_valid = local_bits(vl, c) != 0;
      req[c].w.last = 1;
      req[c].w.strb = strb_t'((1 << ((local_bits(vl, c) + 7) / 8)) - 1);
      for (int b = 0; b < local_bits(vl, c); b++)
        req[c].w.data[b] = pattern((b / Lanes) * Lanes * C + c * Lanes + b % Lanes);
    end
    for (int cycle = 0; cycle < 50; cycle++) begin
      for (int c = 0; c < C; c++) out_resp[c].w_ready = cycle >= 8;
      @(posedge clk);
      for (int c = 0; c < C; c++) begin
        if (stalled[c] && (!out_req[c].w_valid || out_req[c].w !== held[c]))
          $fatal(1, "C=%0d VL=%0d stalled W payload changed c=%0d", C, vl, c);
        stalled[c] = out_req[c].w_valid && !out_resp[c].w_ready;
        held[c] = out_req[c].w;
        if ((out_req[c].w_valid && out_resp[c].w_ready) !=
            (out_req[0].w_valid && out_resp[0].w_ready))
          $fatal(1, "C=%0d VL=%0d split memory W handshake c=%0d", C, vl, c);
        if (req[c].w_valid && resp[c].w_ready) begin
          if (accepted[c]) $fatal(1, "duplicate W c=%0d", c);
          accepted[c] = 1;
        end
      end
      if (out_req[0].w_valid && out_resp[0].w_ready) begin
        memory_beats++;
        for (int b = 0; b < vl; b++)
          if (out_req[b / 128].w.data[b % 128] !== pattern(b))
            $fatal(1, "C=%0d VL=%0d incorrect stored mask bit %0d", C, vl, b);
      end
      @(negedge clk);
      for (int c = 0; c < C; c++) if (accepted[c]) req[c].w_valid = 0;
      if (dut.wr_cnt_q == 0 && memory_beats == 1) break;
    end
    for (int c = 0; c < C; c++)
      if (accepted[c] != (local_bits(vl, c) != 0))
        $fatal(1, "C=%0d VL=%0d missing W c=%0d", C, vl, c);
    if (memory_beats != 1 || dut.wr_cnt_q != 0)
      $fatal(1, "C=%0d VL=%0d write conservation/tracker failure", C, vl);
  endtask

  always @(posedge clk) if (rst_n && (dut.rd_cnt_q > 16 || dut.wr_cnt_q > 16))
    $fatal(1, "C=%0d tracker occupancy out of bounds", C);
  initial begin
    done = 0; rst_n = 0; req = '0; out_resp = '0; ar_meta = '0; aw_meta = '0;
    repeat (3) @(negedge clk);
    rst_n = 1;
    foreach (lengths[i]) begin
      address(lengths[i], 0);
      load_data(lengths[i]);
      address(lengths[i], 1);
      store_data(lengths[i]);
    end
    $display("PASS mask transfers: C=%0d, 24 VLs, loads and stores", C);
    done = 1;
  end
endmodule


module shuffle_stage_store_case #(parameter int C = 2)(output logic done);
  import ara_pkg::*;
  import rvv_pkg::*;
  localparam int Lanes = 4;
  localparam int Beats = 32;
  typedef logic [63:0] addr_t;
  typedef logic id_t;
  typedef logic user_t;
  typedef logic [127:0] data_t;
  typedef logic [15:0] strb_t;
  `AXI_TYPEDEF_AW_CHAN_T(aw_t, addr_t, id_t, user_t)
  `AXI_TYPEDEF_AR_CHAN_T(ar_t, addr_t, id_t, user_t)
  `AXI_TYPEDEF_W_CHAN_T(w_t, data_t, strb_t, user_t)
  `AXI_TYPEDEF_B_CHAN_T(b_t, id_t, user_t)
  `AXI_TYPEDEF_R_CHAN_T(r_t, data_t, id_t, user_t)
  `AXI_TYPEDEF_REQ_T(req_t, aw_t, w_t, ar_t)
  `AXI_TYPEDEF_RESP_T(resp_t, b_t, r_t)
  logic clk = 0, rst_n;
  always #5 clk = ~clk;
  req_t [C-1:0] req, out_req;
  resp_t [C-1:0] resp, out_resp;
  cluster_metadata_t [C-1:0] ar_meta, aw_meta;
  int received[C];
  bit [C-1:0] stalled;
  w_t [C-1:0] held;
  vew_e width;
  bit indexed_phase, checking, partial_pair;
  int tag;

  shuffle_stage #(.NrLanes(Lanes), .NrClusters(C), .ClusterAxiDataWidth(128),
    .AxiAddrWidth(64), .axi_r_t(r_t), .axi_w_t(w_t),
    .axi_req_t(req_t), .axi_resp_t(resp_t)) dut (
    .clk_i(clk), .rst_ni(rst_n), .aw_metadata_i(aw_meta), .ar_metadata_i(ar_meta),
    .idx_completed_o(), .axi_req_i(req), .axi_req_o(out_req),
    .axi_resp_i(out_resp), .axi_resp_o(resp));

  function automatic byte pattern(input int b);
    return 8'((b * 37 + b / 251 + tag * 19) ^ (b >> 8));
  endfunction

  // The reference uses the architectural element-to-cluster mapping, not the
  // shuffle network: four consecutive elements per cluster, then repeat.
  function automatic data_t source(input int c, input int beat);
    data_t data;
    int bytes_per_element, local_byte, element, global_byte;
    bytes_per_element = 1 << width;
    for (int b = 0; b < 16; b++) begin
      local_byte = beat * 16 + b;
      element = local_byte / bytes_per_element;
      global_byte = ((element / Lanes) * Lanes * C + c * Lanes +
                     element % Lanes) * bytes_per_element + local_byte % bytes_per_element;
      data[8*b+:8] = pattern(global_byte);
    end
    return data;
  endfunction

  always @(posedge clk) if (rst_n && checking) begin
    for (int c = 0; c < C; c++) begin
      if (stalled[c] && (!out_req[c].w_valid || out_req[c].w !== held[c]))
        $fatal(1, "C=%0d EW=%0d stalled store changed c=%0d", C, width, c);
      stalled[c] = out_req[c].w_valid && !out_resp[c].w_ready;
      held[c] = out_req[c].w;
      if (out_req[c].w_valid && out_resp[c].w_ready) begin
        if (indexed_phase) begin
          if (c != 0 || received[c] != 0 || out_req[c].w.data !== data_t'(tag) ||
              !out_req[c].w.last || out_req[c].w.strb !== strb_t'('1))
            $fatal(1, "C=%0d wrong indexed store c=%0d", C, c);
        end else begin
          automatic int beat = received[c] % Beats;
          automatic bit unused_slice = partial_pair && received[c] == Beats-1 && c != 0;
          automatic strb_t expected_strb = unused_slice ? '0 : '1;
          if (received[c] >= (partial_pair ? 2*Beats : Beats) ||
              out_req[c].w.strb !== expected_strb ||
              (c == 0 && out_req[c].w.last != (beat == Beats-1)))
            $fatal(1, "C=%0d EW=%0d wrong store length/strobes c=%0d beat=%0d",
                   C, width, c, received[c]);
          for (int b = 0; b < 16; b++)
            if (!unused_slice &&
                out_req[c].w.data[8*b+:8] !== pattern((received[c]*C+c)*16+b))
              $fatal(1, "C=%0d EW=%0d wrong data c=%0d beat=%0d byte=%0d",
                     C, width, c, received[c], b);
        end
        received[c]++;
      end
    end
    if (dut.wr_cnt_q > 16) $fatal(1, "write tracker underflow/overflow");
  end

  task automatic address(input bit indexed_store, input bit partial_tail = 0);
    bit [C-1:0] accepted;
    accepted = '0;
    @(negedge clk);
    for (int c = 0; c < C; c++) begin
      aw_meta[c] = '{vew:indexed_store ? EW64 : width,
        vl:vlen_cluster_t'(indexed_store ? 1 :
                          partial_tail ? ((Beats-1)*C+1)*Lanes : Beats*16*C/(1 << width)),
        op:indexed_store ? VSXE : VSE, default:'0};
      req[c].aw.addr = 64'h80001000;
      req[c].aw.len = indexed_store ? 0 : (partial_tail && c != 0) ? Beats-2 : Beats-1;
      req[c].aw.size = indexed_store ? 3 : 4;
      req[c].aw.burst = axi_pkg::BURST_INCR;
      req[c].aw_valid = indexed_store ? c == 0 : c != C-1;
    end
    for (int cycle = 0; cycle < 30; cycle++) begin
      if (cycle == 3 && !indexed_store) req[C-1].aw_valid = 1;
      @(posedge clk);
      for (int c = 0; c < C; c++)
        if (req[c].aw_valid && resp[c].aw_ready) accepted[c] = 1;
      @(negedge clk);
      for (int c = 0; c < C; c++) if (accepted[c]) req[c].aw_valid = 0;
      if (indexed_store ? accepted[0] : (&accepted)) return;
    end
    $fatal(1, "C=%0d store address timeout", C);
  endtask

  task automatic run_case(input vew_e ew, input bit backpressure);
    int sent[C];
    width = ew; tag++; indexed_phase = 0; checking = 1; stalled = '0;
    foreach (received[c]) begin received[c] = 0; sent[c] = 0; end
    address(0);
    // Queue the next operation before the preceding W packet drains.
    address(1);
    for (int cycle = 0; cycle < 300; cycle++) begin
      for (int c = 0; c < C; c++) begin
        req[c].w_valid = sent[c] < Beats;
        req[c].w.data = source(c, sent[c]);
        req[c].w.strb = '1;
        req[c].w.last = sent[c] == Beats-1;
        out_resp[c].w_ready = !backpressure || cycle % 11 >= 5;
      end
      @(posedge clk);
      for (int c = 0; c < C; c++)
        if (req[c].w_valid && resp[c].w_ready) sent[c]++;
      @(negedge clk);
      if (received[0] == Beats) break;
    end
    req = '0;
    for (int c = 0; c < C; c++)
      if (sent[c] != Beats || received[c] != Beats)
        $fatal(1, "C=%0d EW=%0d lost tail c=%0d sent=%0d received=%0d",
               C, width, c, sent[c], received[c]);
    indexed_phase = 1;
    foreach (received[c]) received[c] = 0;
    req[0].w_valid = 1; req[0].w.data = data_t'(tag);
    req[0].w.strb = '1; req[0].w.last = 1;
    for (int c = 0; c < C; c++) out_resp[c].w_ready = 1;
    do @(posedge clk); while (!resp[0].w_ready);
    @(negedge clk); req[0].w_valid = 0;
    repeat (5) @(negedge clk);
    if (received[0] != 1 || dut.wr_cnt_q != 0)
      $fatal(1, "C=%0d indexed store did not complete", C);
    checking = 0;
  endtask

  task automatic run_partial_pair;
    int sent[C];
    width = EW32; tag++; indexed_phase = 0; partial_pair = 1; checking = 1; stalled = '0;
    foreach (received[c]) begin received[c] = 0; sent[c] = 0; end
    address(0, 1);
    address(0);
    for (int cycle = 0; cycle < 300; cycle++) begin
      for (int c = 0; c < C; c++) begin
        // Cluster 0 supplies the last round alone. Its peers already present
        // the next store's first beat with all byte strobes asserted.
        automatic int first_beats = c == 0 ? Beats : Beats-1;
        automatic int beat = sent[c] + int'(c != 0 && sent[c] >= first_beats);
        req[c].w_valid = sent[c] < first_beats+Beats;
        req[c].w.data = source(c, beat);
        req[c].w.strb = '1;
        req[c].w.last = sent[c] == first_beats-1 || sent[c] == first_beats+Beats-1;
        out_resp[c].w_ready = cycle % 11 >= 5;
      end
      @(posedge clk);
      for (int c = 0; c < C; c++)
        if (req[c].w_valid && resp[c].w_ready) sent[c]++;
      @(negedge clk);
      if (received[0] == 2*Beats) break;
    end
    req = '0;
    for (int c = 0; c < C; c++)
      if (sent[c] != 2*Beats-int'(c != 0) || received[c] != 2*Beats)
        $fatal(1, "C=%0d partial pair lost data c=%0d sent=%0d received=%0d",
               C, c, sent[c], received[c]);
    if (dut.wr_cnt_q != 0) $fatal(1, "C=%0d partial pair did not retire", C);
    checking = 0;
    partial_pair = 0;
  endtask

  initial begin
    done = 0; rst_n = 0; req = '0; out_resp = '0; ar_meta = '0; aw_meta = '0;
    checking = 0; partial_pair = 0; stalled = '0; tag = 0;
    repeat (3) @(negedge clk);
    rst_n = 1;
    for (int c = 0; c < C; c++) out_resp[c].aw_ready = 1;
    // Reuse tracker entries as well as changing the route of the queued store.
    repeat (3)
      for (int ew = 0; ew < 3; ew++) begin
        run_case(vew_e'(ew), 0);
        run_case(vew_e'(ew), 1);
      end
    run_partial_pair();
    $display("PASS store transitions: C=%0d, 19 queued store pairs", C);
    done = 1;
  end
endmodule


module shuffle_stage_tb;
  logic [3:0] mask_done, store_done;
  for (genvar config_id = 0; config_id < 4; config_id++) begin : configs
    localparam int C = 2 << config_id;
    shuffle_stage_mask_case #(.C(C)) masks(mask_done[config_id]);
    shuffle_stage_store_case #(.C(C)) stores(store_done[config_id]);
  end
  initial begin
    wait ((&mask_done) && (&store_done));
    $display("SHUFFLE STAGE REGRESSION PASS");
    $finish;
  end
  initial begin
    #100000;
    if (!(&mask_done)) $fatal(1, "shuffle_stage mask transfer timeout");
  end
  initial begin
    #200000;
    $fatal(1, "shuffle_stage regression timed out");
  end
endmodule
