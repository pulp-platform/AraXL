// Copyright 2026 ETH Zurich and University of Bologna.
// Solderpad Hardware License, Version 0.51, see LICENSE for details.
// SPDX-License-Identifier: SHL-0.51

// Keep DUT logic separate from the timing drivers in the Verilator build.
`ifdef VERILATOR
  `verilator_config
  no_inline -module "masku"
  `verilog
`endif

// Scalar mask instructions and native prefix generation exercise MASKU only.
module masku_tb;
  import ara_pkg::*;
  import rvv_pkg::*;
  localparam int L = 4;
  localparam int WordBits = L * ELEN;
  typedef logic [$clog2(L*ELENB)-1:0] byte_index_t;
  typedef byte_index_t [L-1:0][ELENB-1:0] byte_order_t;

  function automatic byte_order_t lane_byte_order();
    byte_order_t order;
    for (int lane = 0; lane < L; lane++)
      for (int b = 0; b < ELENB; b++)
        order[lane][b] = byte_index_t'(deshuffle_index(lane*ELENB+b, L, EW8));
    return order;
  endfunction

  // The EW8 lane mapping is constant. Build it once at elaboration so
  // the timing drivers only look up a byte index on each simulated cycle.
  localparam byte_order_t LaneByteOrder = lane_byte_order();

  logic clk = 0, rst_n = 0;
  // The same instance runs all eight configurations. Keep the complete
  // cycle-based sweep within the suite's 2 ms simulation limit.
  always #2 clk = ~clk;
  int cluster_count, cluster_id;
  num_cluster_t log_clusters;
  pe_req_t req;
  logic req_valid, req_ready;
  pe_resp_t resp;
  logic [NrVInsn-1:0] running = '0;
  elen_t scalar;
  logic scalar_valid;
  elen_t [L-1:0][NrMaskFUnits+1:0] operands;
  logic [L-1:0][NrMaskFUnits+1:0] valid, ready;
  logic [L-1:0] result_req, result_gnt = '1;
  logic [L-1:0] vector_final_gnt;
  bit testing_vector_result;
  elen_t [L-1:0] result_data;
  logic [L-1:0][ELENB-1:0] result_be;
  logic [L-1:0][9:0] result_addr;
  iota_carry_t iota_tx;
  vlen_cluster_t iota_rx;
  logic iota_tx_valid, iota_tx_ready = 0, iota_rx_valid = 0, iota_rx_ready;

  masku #(.NrLanes(L), .vaddr_t(logic [9:0])) dut (
    .clk_i(clk), .rst_ni(rst_n), .cluster_id_i(id_cluster_t'(cluster_id)),
    .num_clusters_i(log_clusters), .pe_req_i(req),
    .pe_req_valid_i(req_valid), .pe_vinsn_running_i(running),
    .pe_req_ready_o(req_ready), .pe_resp_o(resp),
    .result_scalar_o(scalar), .result_scalar_valid_o(scalar_valid),
    .masku_operand_i(operands), .masku_operand_valid_i(valid),
    .masku_operand_ready_o(ready), .masku_result_req_o(result_req),
    .masku_result_id_o(), .masku_result_addr_o(result_addr), .masku_result_wdata_o(result_data),
    .masku_result_be_o(result_be), .masku_result_gnt_i(result_gnt),
    .masku_result_final_gnt_i(testing_vector_result ? vector_final_gnt : result_gnt),
    .iota_tx_o(iota_tx), .iota_tx_valid_o(iota_tx_valid), .iota_tx_ready_i(iota_tx_ready),
    .iota_rx_i(iota_rx), .iota_rx_valid_i(iota_rx_valid), .iota_rx_ready_o(iota_rx_ready),
    .mask_o(), .mask_valid_o(), .mask_valid_lane_o(), .lane_mask_ready_i('0),
    .vldu_mask_ready_i(1'b0), .vstu_mask_ready_i(1'b0), .sldu_mask_ready_i(1'b0));

  // Keep the instruction active until the mask unit reports completion.
  always @(posedge clk) begin
    vector_final_gnt <= result_req & result_gnt;
    if (!rst_n) running <= '0;
    else running <= (running | (req_valid && req_ready ? NrVInsn'(1) : '0)) & ~resp.vinsn_done;
  end

  // Use independent bit patterns so a shifted mask or duplicated word changes the count.
  function automatic bit source_bit(int i, int pattern);
    case (pattern)
      0: return 1;
      1: return (i * 13 + i / 7 + cluster_count) % 17 < 9;
      2: return 0;
      3: return i == WordBits + 1;
      4: return i == 15 || i == 17 || i == VLEN-1;
      5: return i == VLEN-1;
      default: return i == 5;
    endcase
  endfunction
  function automatic bit predicate_bit(int i, int pattern);
    return pattern != 7 && (pattern != 1 ? (pattern != 4 || i != 15) :
      ((i * 7 + i / 5 + cluster_count) % 13 < 6));
  endfunction

  task automatic run_case(int vl, bit masked, int pattern, int delay_mask, bit first = 0);
    int words, a_word[L], m_word[L], expected, elapsed, global_vl;
    bit got_result;
    bit [L-1:0] a_offered, m_offered;
    words = (vl + WordBits - 1) / WordBits;
    // Select a legal global VL that gives this cluster the requested local VL.
    global_vl = (vl / L) * L * cluster_count + (vl % L ? cluster_id * L + vl % L : 0);
    expected = first ? -1 : 0;
    for (int i = 0; i < vl; i++)
      if (source_bit(i, pattern) && (!masked || predicate_bit(i, pattern))) begin
        if (!first) expected++;
        else if (expected == -1) expected = (i / L) * L * cluster_count + i % L + cluster_id*L;
      end
    a_word = '{default:0};
    m_word = '{default:0};
    a_offered = '0;
    m_offered = '0;
    @(negedge clk);
    req = '0;
    req.op = first ? VFIRST : VCPOP;
    req.vfu = VFU_MaskUnit;
    req.vm = !masked;
    req.vl = vlen_t'((vl+7)/8);
    req.vl_org = vlen_t'(vl);
    req.vl_cluster_org = vlen_cluster_t'(global_vl);
    req.vl_cluster = vlen_cluster_t'((global_vl+7)/8);
    req.vtype.vsew = EW8;
    req.eew_vmask = EW8;
    req_valid = 1;
    do @(posedge clk); while (!req_ready);
    @(negedge clk);
    req_valid = 0;
    // The next request may change while the previous instruction still owns its operands.
    req = '0;
    req.op = VADD;
    got_result = 0;
    for (elapsed = 0; elapsed < 2000; elapsed++) begin
      operands = '0;
      valid = '0;
      for (int lane = 0; lane < L; lane++) begin
        // Once offered, each operand stays valid until the unit accepts it.
        // Delay the last source lane too, so short counts cannot retire it early.
        if (a_word[lane] < words && elapsed % 11 != 0 && elapsed >= (lane == L-1 ? 9 : 0))
          a_offered[lane] = 1;
        if (masked && m_word[lane] < words && elapsed >= (lane == L-1 ? delay_mask : 0) &&
            elapsed % 7 != 0) m_offered[lane] = 1;
        valid[lane][2] = a_offered[lane];
        valid[lane][0] = m_offered[lane];
        for (int byte_idx = 0; byte_idx < ELENB; byte_idx++) begin
          int seq = LaneByteOrder[lane][byte_idx];
          for (int b = 0; b < 8; b++) begin
            operands[lane][2][8*byte_idx+b] = source_bit(a_word[lane]*WordBits+8*seq+b, pattern);
            operands[lane][0][8*byte_idx+b] = predicate_bit(m_word[lane]*WordBits+8*seq+b, pattern);
          end
        end
      end
      @(posedge clk);
      for (int lane = 0; lane < L; lane++) begin
        if (ready[lane][2] && valid[lane][2]) begin
          a_word[lane]++;
          a_offered[lane] = 0;
        end
        if (ready[lane][0] && valid[lane][0]) begin
          m_word[lane]++;
          m_offered[lane] = 0;
        end
      end
      if (scalar_valid) begin
        if (scalar !== (first && expected == -1 ? (elen_t'(1) << 63) - 1 : elen_t'(expected)))
          $fatal(1, "C=%0d VL=%0d first=%0d masked=%0d got=%0d expected=%0d", cluster_count, vl, first, masked, scalar, expected);
        got_result = 1;
      end
      @(negedge clk);
      if (got_result) break;
    end
    if (!got_result) $fatal(1, "C=%0d VL=%0d scalar mask operation timed out", cluster_count, vl);
    for (int lane = 0; lane < L; lane++)
      if (a_word[lane] != words || m_word[lane] != (masked ? words : 0))
        $fatal(1, "C=%0d VL=%0d lane=%0d source/predicate handshake mismatch", cluster_count, vl, lane);
    valid = '0;
    repeat (3) @(negedge clk);
  endtask

  task automatic run_prefix_case(int vl, bit masked, int which_boundary, ara_op_e op);
    int words, b_word[L], m_word[L], writes[L], global_vl;
    elen_t boundary;
    bit finished;
    bit [L-1:0] b_offered, m_offered, stalled;
    elen_t [L-1:0] held_data;
    logic [L-1:0][9:0] held_addr;
    logic [L-1:0][ELENB-1:0] held_be;
    global_vl = (vl/L)*L*cluster_count + (vl%L ? cluster_id*L + vl%L : 0);
    case (which_boundary)
      0: boundary = 0;
      1: boundary = global_vl/2;
      2: boundary = global_vl-1;
      default: boundary = 64'h7fff_ffff_ffff_ffff;
    endcase
    words = (vl+WordBits-1)/WordBits;
    b_word = '{default:0}; m_word = '{default:0}; writes = '{default:0};
    b_offered = '0; m_offered = '0; stalled = '0; finished = 0;
    @(negedge clk);
    req = '0;
    req.op = op;
    req.vfu = VFU_MaskUnit;
    req.vm = !masked;
    req.use_vd = 1;
    req.use_vd_op = 1;
    req.vd = 16;
    req.scalar_op = boundary;
    req.vl = vlen_t'(vl);
    req.vl_org = vlen_t'(vl);
    req.vl_cluster = vlen_cluster_t'(global_vl);
    req.vl_cluster_org = vlen_cluster_t'(global_vl);
    req.vtype.vsew = EW64;
    req.eew_vd_op = EW64;
    req_valid = 1;
    do @(posedge clk); while (!req_ready);
    @(negedge clk); req_valid = 0;
    req = '0;
    req.op = VADD;
    for (int elapsed = 0; elapsed < 2000; elapsed++) begin
      operands = '0; valid = '0;
      for (int lane=0; lane<L; lane++) begin
        if (b_word[lane] < words && elapsed >= (lane==L-1 ? (which_boundary%2 ? 37 : 11) : 0)) b_offered[lane] = 1;
        if (masked && m_word[lane] < words && elapsed >= (lane==L-1 ? 23 : 0)) m_offered[lane] = 1;
        valid[lane][1] = b_offered[lane]; valid[lane][0] = m_offered[lane];
        result_gnt[lane] = elapsed % 7 > 2 && elapsed % 5 != lane;
        for (int byte_idx=0; byte_idx<ELENB; byte_idx++) begin
          int seq = LaneByteOrder[lane][byte_idx];
          for (int bit_idx=0; bit_idx<8; bit_idx++) begin
            operands[lane][1][8*byte_idx+bit_idx] = source_bit(b_word[lane]*WordBits+8*seq+bit_idx,1);
            operands[lane][0][8*byte_idx+bit_idx] = predicate_bit(m_word[lane]*WordBits+8*seq+bit_idx,1);
          end
        end
      end
      @(posedge clk);
      for (int lane=0; lane<L; lane++) begin
        if (stalled[lane] && (!result_req[lane] || result_data[lane] !== held_data[lane] ||
            result_addr[lane] !== held_addr[lane] || result_be[lane] !== held_be[lane]))
          $fatal(1, "First-hit mask result changed under backpressure C=%0d Id=%0d", cluster_count, cluster_id);
        stalled[lane] = result_req[lane] && !result_gnt[lane];
        held_data[lane] = result_data[lane]; held_addr[lane] = result_addr[lane]; held_be[lane] = result_be[lane];
        if (valid[lane][1] && ready[lane][1]) begin b_word[lane]++; b_offered[lane]=0; end
        if (valid[lane][0] && ready[lane][0]) begin m_word[lane]++; m_offered[lane]=0; end
        if (result_req[lane] && result_gnt[lane]) begin
          if (result_addr[lane] != 10'(vaddr(16,L)+writes[lane])) $fatal(1,"First-hit mask result address mismatch");
          for (int byte_idx=0; byte_idx<ELENB; byte_idx++) begin
            int seq = LaneByteOrder[lane][byte_idx];
            if (result_be[lane][byte_idx] != (writes[lane]*WordBits+8*seq < vl))
              $fatal(1,"First-hit mask byte enable mismatch");
            if (result_be[lane][byte_idx])
              for (int b=0; b<8; b++) begin
                int local_bit = writes[lane]*WordBits+8*seq+b;
                int global_bit = (local_bit/L)*L*cluster_count + cluster_id*L + local_bit%L;
                bit expected = source_bit(local_bit,1);
                if (local_bit < vl && (!masked || predicate_bit(local_bit,1)))
                  case (op)
                    VMSBF: expected = global_bit < boundary;
                    VMSOF: expected = global_bit == boundary;
                    default: expected = global_bit <= boundary;
                  endcase
                if (result_data[lane][8*byte_idx+b] !== expected)
                  $fatal(1,"First-hit mask C=%0d Id=%0d VL=%0d masked=%0d bit=%0d got=%0d expected=%0d",cluster_count,cluster_id,vl,masked,local_bit,result_data[lane][8*byte_idx+b],expected);
              end
          end
          writes[lane]++;
        end
      end
      if (resp.vinsn_done[0]) finished=1;
      @(negedge clk);
      if (finished) break;
    end
    if (!finished) $fatal(1,"First-hit mask timed out C=%0d VL=%0d",cluster_count,vl);
    for (int lane=0; lane<L; lane++)
      if (writes[lane] != words || b_word[lane] != words || m_word[lane] != (masked ? words : 0))
        $fatal(1,"First-hit mask lost/duplicated operands or results");
    result_gnt = '1; valid = '0;
    repeat(3) @(negedge clk);
  endtask

  task automatic run_vector_result_case(int vl, vew_e sew, bit masked, int pattern,
                                       ara_op_e op = VIOTA, int vstart = 0);
    int prefix[], b_word, m_word, rx_group, tx_group, written, elements_per_lane;
    int local_vl, local_start, expected_writes, group_count, expected_sends, base, words;
    bit seen[], held, finished;
    iota_carry_t saved;
    prefix = new[vl+1];
    seen = new[vl];
    prefix[0] = 0;
    b_word = 0;
    m_word = 0;
    tx_group = 0;
    written = 0;
    for (int i = 0; i < vl; i++)
      prefix[i+1] = prefix[i] + int'(source_bit(i, pattern) && (!masked || predicate_bit(i, pattern)));
    local_vl = cluster_local_vl(vlen_cluster_t'(vl), L, log_clusters, id_cluster_t'(cluster_id));
    local_start = cluster_local_vl(vlen_cluster_t'(vstart), L, log_clusters, id_cluster_t'(cluster_id));
    if (local_start >= local_vl) return;
    group_count = (local_vl+L-1)/L;
    words = (local_vl+WordBits-1)/WordBits;
    elements_per_lane = ELENB >> sew;
    expected_sends = 0;
    expected_writes = 0;
    for (int g = 0; g < group_count; g++) begin
      base = (g*cluster_count + cluster_id)*L;
      expected_sends += int'(op == VIOTA && cluster_count > 1 && base+L < vl);
      for (int lane = 0; lane < L; lane++)
        if (base+lane >= vstart && base+lane < vl && (!masked || predicate_bit(base+lane, pattern)))
          expected_writes++;
    end
    rx_group = (op == VID || cluster_count == 1) ? group_count : int'(cluster_id == 0);

    req = '0;
    req.op = op;
    req.vfu = VFU_MaskUnit;
    req.vm = !masked;
    req.vl = vlen_t'(local_vl);
    req.vl_cluster = vlen_cluster_t'(vl);
    req.vstart = vlen_t'(local_start);
    req.vtype.vsew = sew;
    testing_vector_result = 1;
    req_valid = 1;
    @(posedge clk);
    if (!req_ready) $fatal(1,"MASKU busy at %s issue",op.name());
    @(negedge clk);
    req_valid = 0;

    for (int cycle = 0; cycle < 2000; cycle++) begin
      iota_tx_ready = cycle%11 >= 6;
      iota_rx_valid = cycle >= 7 && rx_group < group_count;
      iota_rx = iota_rx_valid ? prefix[(rx_group*cluster_count + cluster_id)*L] : '0;
      valid = '0;
      for (int lane = 0; lane < L; lane++) begin
        valid[lane][1] = op == VIOTA && b_word < words && cycle >= lane;
        valid[lane][0] = masked && m_word*WordBits < local_vl && cycle >= lane+9;
        result_gnt[lane] = cycle%7 > lane;
        for (int b = 0; b < ELEN; b++) begin
          int offset = LaneByteOrder[lane][b/8]*8+b%8;
          int src_local = b_word*WordBits+offset;
          int pred_local = m_word*WordBits+offset;
          operands[lane][1][b] = source_bit((src_local/L*cluster_count+cluster_id)*L+src_local%L, pattern);
          operands[lane][0][b] = predicate_bit((pred_local/L*cluster_count+cluster_id)*L+pred_local%L, pattern);
        end
      end
      @(posedge clk);
      if (op == VID && (iota_rx_ready || iota_tx_valid || ready[0][1]))
        $fatal(1,"VID used the carry interface or requested a source operand");
      if (ready[0][1] && valid[0][1]) b_word++;
      if (ready[0][0] && valid[0][0]) m_word++;
      if (iota_rx_ready && iota_rx_valid) rx_group++;
      if (held && (!iota_tx_valid || iota_tx !== saved)) $fatal(1,"Iota carry changed while stalled");
      held = iota_tx_valid && !iota_tx_ready;
      saved = iota_tx;
      if (iota_tx_valid && iota_tx_ready) begin
        base = (tx_group*cluster_count+cluster_id)*L;
        if (base+L >= vl || iota_tx.count != prefix[base+L] ||
            iota_tx.dst_cluster != (cluster_id+1)%cluster_count)
          $fatal(1,"Wrong iota carry C=%0d id=%0d VL=%0d group=%0d",cluster_count,cluster_id,vl,tx_group);
        tx_group++;
      end
      for (int lane = 0; lane < L; lane++) begin
        if (result_req[lane] && result_gnt[lane]) begin
          for (int e = 0; e < elements_per_lane; e++) begin
            int offset = e << sew;
            int local_element = int'(result_addr[lane])*elements_per_lane*L +
              (deshuffle_index(lane*ELENB+offset, L, sew) >> sew);
            int index = (local_element/L*cluster_count+cluster_id)*L+local_element%L;
            bit enabled = index >= vstart && index < vl && (!masked || predicate_bit(index, pattern));
            elen_t value = op == VID ? elen_t'(index) : (index < vl ? elen_t'(prefix[index]) : '0);
            for (int b = 0; b < (1 << sew); b++) begin
              if (result_be[lane][offset+b] != enabled ||
                  (enabled && result_data[lane][8*(offset+b) +: 8] != 8'(value >> (8*b))))
                $fatal(1,"Wrong %s result C=%0d id=%0d VL=%0d EW=%0d i=%0d",op.name(),cluster_count,cluster_id,vl,sew,index);
            end
            if (enabled) begin
              if (seen[index]) $fatal(1,"Duplicate MASKU vector write");
              seen[index] = 1;
              written++;
            end
          end
        end
      end
      finished = resp.vinsn_done[0];
      @(negedge clk);
      if (finished) break;
    end
    if (!finished || written != expected_writes || tx_group != expected_sends || rx_group != group_count ||
        b_word != (op == VIOTA ? words : 0) || m_word != (masked ? words : 0))
      $fatal(1,"%s timed out or lost a handshake C=%0d id=%0d VL=%0d",op.name(),cluster_count,cluster_id,vl);
    result_gnt = '1;
    valid = '0;
    iota_rx_valid = 0;
    repeat (3) @(negedge clk);
    testing_vector_result = 0;
  endtask

  task automatic run_config;
    // Include both sides of a full word and the largest local mask.
    int lengths[19];
    int prefix_lengths[10];
    ara_op_e prefix_ops[3];
    lengths = '{1, 3, 4, 5, 15, 16, 17, 4*cluster_count-1,
        4*cluster_count, 4*cluster_count+1, 127, 128, 191, 192,
        255, 256, 257, 513, VLEN};
    prefix_lengths = '{1, 3, 4, 5, 127, 255, 256, 257, 513, VLEN};
    prefix_ops = '{VMSBF, VMSOF, VMSIF};
    req = '0;
    req_valid = 0;
    operands = '0;
    valid = '0;
    result_gnt = '1;
    repeat (3) @(negedge clk);
    rst_n = 1;

    foreach (lengths[i])
      for (int pattern = 0; pattern < 7; pattern++)
        for (int form = 0; form < 4; form++) begin
          // Bit 0 selects the predicate and bit 1 selects VFIRST over VCPOP.
          run_case(lengths[i], form[0], pattern, form[0] ? 23 : 0, form[1]);
        end
    $display("PASS vcpop slices: C=%0d Id=%0d cases=532", cluster_count, cluster_id);
    foreach (prefix_lengths[n])
      for (int boundary = 0; boundary < 4; boundary++)
        foreach (prefix_ops[op])
          for (int masked = 0; masked < 2; masked++)
            run_prefix_case(prefix_lengths[n], bit'(masked), boundary, prefix_ops[op]);
    $display("PASS mask prefixes: C=%0d Id=%0d cases=240", cluster_count, cluster_id);
    for (int ew = 0; ew < 4; ew++) begin
      run_vector_result_case(L*cluster_count+1, vew_e'(ew), 0, 6);
      run_vector_result_case(263, vew_e'(ew), 0, 0);
      run_vector_result_case(WordBits*cluster_count+L+1, vew_e'(ew), 1, 1);
      run_vector_result_case(L*cluster_count+1, vew_e'(ew), 1, 7);
      run_vector_result_case(2*L*cluster_count+1, vew_e'(ew), 1, 1, VID);
      run_vector_result_case(259, vew_e'(ew), 0, 0, VID, L+1);
      run_vector_result_case(WordBits*cluster_count+L+1, vew_e'(ew), 1, 1, VID,
                             WordBits*cluster_count-L-1);
    end
  endtask

  initial begin
    cluster_count = 1;
    cluster_id = 0;
    log_clusters = '0;
    repeat (3) @(negedge clk);
    rst_n = 1;
    for (int ew = 0; ew < 4; ew++) begin
      run_vector_result_case(263, vew_e'(ew), 1, 1);
      run_vector_result_case(263, vew_e'(ew), 1, 1, VID, 253);
    end
    $display("PASS iota MASKU: C=1 cases=4");
    // Cluster count and ID are runtime inputs to the DUT. Reuse one instance
    // and reset between configurations so no test inherits an earlier state.
    for (int encoding = 1; encoding <= 4; encoding++) begin
      for (int endpoint = 0; endpoint < 2; endpoint++) begin
        @(negedge clk);
        rst_n = 0;
        log_clusters = num_cluster_t'(encoding);
        cluster_count = 1 << encoding;
        cluster_id = endpoint == 0 ? 0 : cluster_count - 1;
        run_config();
      end
      $display("PASS masku: C=%0d scalar_cases=1064 prefix_cases=480", cluster_count);
      $display("PASS iota MASKU: C=%0d cases=32", cluster_count);
      $display("PASS vid MASKU: C=%0d cases=24", cluster_count);
    end
    $display("MASKU REGRESSION PASS");
    $finish;
  end

  initial begin
    #1500000;
    $fatal(1, "masku regression timed out");
  end
endmodule
