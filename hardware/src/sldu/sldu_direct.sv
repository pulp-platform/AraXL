// Copyright 2026 ETH Zurich and University of Bologna.
// Solderpad Hardware License, Version 0.51, see LICENSE for details.
// SPDX-License-Identifier: SHL-0.51

// Streams vslideup and vslidedown one vector register file row at a time.
// Source words are routed to their destination lanes, over the ring when crossing
// clusters. Each lane combines adjacent source words as needed for writeback.
// A phase handshake gates the start of each row across all clusters, including
// those with no active destination elements.

module sldu_direct import ara_pkg::*; import rvv_pkg::*; #(
    parameter int unsigned NrLanes = 4,
    parameter type vaddr_t = logic,
    localparam type strb_t = logic [ELENB-1:0]
  ) (
    input  logic clk_i,
    input  logic rst_ni,
    input  id_cluster_t cluster_id_i,
    input  num_cluster_t num_clusters_i,
    input  pe_req_t req_i,
    input  logic start_i,
    output logic active_o,
    output logic done_o,
    output vid_t id_o,
    output logic phase_o,
    input  logic phase_ack_i,
    input  elen_t [NrLanes-1:0] operand_i,
    input  logic [NrLanes-1:0] operand_valid_i,
    output logic [NrLanes-1:0] operand_ready_o,
    output remote_data_t tx_o,
    output logic tx_valid_o,
    input  logic tx_ready_i,
    input  remote_data_t rx_i,
    input  logic rx_valid_i,
    output logic rx_ready_o,
    input  strb_t [NrLanes-1:0] mask_i,
    input  logic [NrLanes-1:0] mask_valid_i,
    output logic mask_ready_o,
    output logic [NrLanes-1:0] result_valid_o,
    output vaddr_t result_addr_o,
    output elen_t [NrLanes-1:0] result_o,
    output strb_t [NrLanes-1:0] result_be_o,
    input  logic [NrLanes-1:0] result_ready_i,
    input  logic [NrLanes-1:0] result_written_i
  );

  localparam int LaneShift = $clog2(NrLanes);
  typedef logic [cf_math_pkg::idx_width(NrLanes+1)-1:0] lane_count_t;
  typedef logic [cf_math_pkg::idx_width(NrLanes)-1:0] lane_idx_t;
  typedef logic [$clog2(ELENB)-1:0] byte_idx_t;
  typedef enum logic [1:0] {Idle, Sync, Transfer, Write} state_t;
  state_t state_d, state_q;

  // A row consists of one 64-bit word from each lane in every cluster.
  // The offset selects the source row and permutes its words across the lanes.
  // After that permutation each lane needs only two consecutive source words.
  elen_t [NrLanes-1:0] previous_d, previous_q, current_d, current_q;
  logic [NrLanes-1:0] received_d, received_q, accepted_d, accepted_q, written_d, written_q;
  lane_count_t send_lane_d, send_lane_q;
  vlen_t row_d, row_q, source_rows_d, source_rows_q, dest_rows_d, dest_rows_q;
  vlen_t offset_rows_d, offset_rows_q, vl_d, vl_q, start_d, start_q;
  vlen_cluster_t offset_d, offset_q, write_limit_d, write_limit_q;
  vaddr_t base_d, base_q;
  vew_e sew_d, sew_q;
  vid_t id_d, id_q;
  logic down_d, down_q, vm_d, vm_q, phase_d, phase_q;

  int unsigned round_shift, lane_shift, word_shift, cluster_lane, lanes_mask;
  int unsigned residual, dest_row, dest_local_start;
  logic lookahead, source_row_present, dest_row_present;
  logic mask_available, row_done, local_receive, send_valid;
  lane_idx_t send_lane, local_dest_lane, rx_lane;
  int unsigned dest_lane;

  assign active_o = state_q != Idle;
  assign done_o = state_q == Sync && (phase_ack_i == phase_q || num_clusters_i == 0) &&
                  int'(row_q) == int'(dest_rows_q) + int'(lookahead);
  assign id_o = id_q;
  assign phase_o = phase_q;

  assign round_shift = LaneShift + int'(num_clusters_i);
  assign lane_shift = int'(EW64) - int'(sew_q);
  assign word_shift = round_shift + lane_shift;
  assign cluster_lane = int'(cluster_id_i) << LaneShift;
  assign lanes_mask = (1 << round_shift) - 1;
  assign residual = int'(offset_q) & ((1 << word_shift) - 1);
  assign lookahead = down_q && residual != 0;
  assign dest_row = int'(row_q) - int'(lookahead);
  assign dest_local_start = dest_row << (LaneShift + lane_shift);
  assign dest_row_present = (!lookahead || row_q != 0) && dest_local_start < int'(vl_q);
  assign source_row_present = down_q ? row_q < source_rows_q :
                             row_q >= offset_rows_q && row_q - offset_rows_q < source_rows_q;

  // A fixed sender order holds TX valid and its payload stable through stalls.
  // Local and remote inputs target distinct lanes because the mapping is a
  // permutation. The cluster barrier leaves the entire next row free for RX.
  assign send_lane = lane_idx_t'(send_lane_q);
  assign dest_lane = (down_q ? cluster_lane + int'(send_lane) - residual :
                               cluster_lane + int'(send_lane) + residual) & lanes_mask;
  assign local_dest_lane = lane_idx_t'(dest_lane & (NrLanes-1));
  assign tx_o = '{data: operand_i[send_lane], src_cluster: cluster_id_i,
                  src_lane: id_lane_t'(send_lane), dst_cluster: id_cluster_t'(dest_lane >> LaneShift),
                  dst_lane: id_lane_t'(local_dest_lane), is_iota: 1'b0};
  assign send_valid = state_q == Transfer && source_row_present && send_lane_q < lane_count_t'(NrLanes) &&
                      operand_valid_i[send_lane];
  assign local_receive = send_valid && tx_o.dst_cluster == cluster_id_i;
  assign tx_valid_o = send_valid && tx_o.dst_cluster != cluster_id_i;
  for (genvar lane = 0; lane < NrLanes; lane++) begin : gen_send
    assign operand_ready_o[lane] = send_lane == lane_idx_t'(lane) &&
                                  (local_receive || (tx_valid_o && tx_ready_i));
  end

  assign rx_lane = lane_idx_t'(rx_i.dst_lane);
  assign rx_ready_o = state_q == Transfer && source_row_present && !received_q[rx_lane];

  // The byte permutation within one lane is its own inverse at each SEW.
  function automatic elen_t permute_bytes(elen_t data, vew_e sew);
    for (int b = 0; b < ELENB; b++)
      permute_bytes[b*8 +: 8] = data[shuffle_index_runtime(vlen_t'(b), 1, sew)*8 +: 8];
  endfunction

  // MASKU presents one coherent word across the lanes and can omit inactive
  // lanes in the tail. Holding the head until retirement keeps BE stable.
  assign mask_available = vm_q || mask_valid_i[0];
  assign result_addr_o = base_q + vaddr_t'(dest_row);
  assign result_valid_o = state_q == Write && dest_row_present && mask_available ?
                          ~accepted_q : '0;
  assign row_done = state_q == Write && (!dest_row_present || (&accepted_q && &written_q));
  assign mask_ready_o = row_done && dest_row_present && !vm_q;

  for (genvar lane = 0; lane < NrLanes; lane++) begin : gen_write_lane
    int unsigned slot_shift;
    logic [$clog2(ELENB):0] byte_shift;
    elen_t aligned_word;
    // For slideup the pair is (source row - 1, source row). For
    // slidedown it is (source row, source row + 1) after the initial read.
    assign slot_shift = (down_q ? cluster_lane + lane + residual :
                         cluster_lane + lane + (1 << word_shift) - residual) >> round_shift;
    assign byte_shift = ($clog2(ELENB)+1)'(slot_shift << int'(sew_q));
    assign aligned_word = residual == 0 ? current_q[lane] :
      elen_t'({current_q[lane], previous_q[lane]} >> {byte_shift, 3'b000});

    elen_t sequential_word;
    strb_t sequential_be;
    for (genvar b = 0; b < ELENB; b++) begin : gen_write_byte
      int unsigned slot, local_element, global_element;
      assign slot = b >> int'(sew_q);
      assign local_element = dest_local_start + (slot << LaneShift) + lane;
      assign global_element = (dest_row << word_shift) + (slot << round_shift) + cluster_lane + lane;
      assign sequential_word[b*8 +: 8] =
        down_q && global_element >= int'(write_limit_q) ? '0 : aligned_word[b*8 +: 8];
      assign sequential_be[b] =
        local_element >= int'(start_q) && local_element < int'(vl_q) &&
        (down_q || global_element >= int'(write_limit_q));
    end
    assign result_o[lane] = permute_bytes(sequential_word, sew_q);
    for (genvar b = 0; b < ELENB; b++) begin : gen_be
      assign result_be_o[lane][b] = sequential_be[byte_idx_t'(shuffle_index_runtime(vlen_t'(b), 1, sew_q))] &&
                                    (vm_q || mask_i[lane][b]);
    end
  end

  always_comb begin : p_next_state
    int unsigned request_shift;
    request_shift = slide_word_shift(req_i.vtype.vsew, NrLanes, num_clusters_i);

    state_d       = state_q;
    phase_d       = phase_q;
    row_d         = row_q;
    source_rows_d = source_rows_q;
    dest_rows_d   = dest_rows_q;
    offset_rows_d = offset_rows_q;
    vl_d          = vl_q;
    start_d       = start_q;
    offset_d      = offset_q;
    write_limit_d = write_limit_q;
    base_d        = base_q;
    sew_d         = sew_q;
    id_d          = id_q;
    down_d        = down_q;
    vm_d          = vm_q;
    previous_d    = previous_q;
    current_d     = current_q;
    received_d    = received_q;
    accepted_d    = accepted_q;
    written_d     = written_q;
    send_lane_d   = send_lane_q;

    case (state_q)
      Idle: begin
        if (start_i) begin
          row_d         = '0;
          previous_d    = '0;
          offset_d      = req_i.slide_offset;
          source_rows_d = slide_source_rows(req_i, NrLanes, num_clusters_i);
          dest_rows_d   = slide_rows(req_i.vl_cluster, request_shift);
          offset_rows_d = vlen_t'(req_i.slide_offset >> request_shift);
          write_limit_d = req_i.op == VSLIDEDOWN ?
            (vlen_cluster_t'(slide_local_vlmax(req_i.vtype)) << num_clusters_i) - req_i.slide_offset :
            req_i.slide_offset;
          vl_d          = req_i.vl;
          start_d       = req_i.vstart;
          base_d        = vaddr_t'(vaddr(req_i.vd, NrLanes));
          sew_d         = req_i.vtype.vsew;
          id_d          = req_i.id;
          down_d        = req_i.op == VSLIDEDOWN;
          vm_d          = req_i.vm;
          phase_d       = ~phase_q;
          state_d       = Sync;
        end
      end
      Sync: begin
        if (phase_ack_i == phase_q || num_clusters_i == 0) begin
          if (done_o)
            state_d = Idle;
          else begin
            current_d   = '0;
            send_lane_d = '0;
            received_d  = '0;
            state_d     = Transfer;
          end
        end
      end
      Transfer: begin
        if (|operand_ready_o)
          send_lane_d = send_lane_q + 1;
        if (local_receive) begin
          current_d[local_dest_lane] = permute_bytes(tx_o.data, sew_q);
          received_d[local_dest_lane] = 1'b1;
        end
        if (rx_valid_i && rx_ready_o) begin
          current_d[rx_lane] = permute_bytes(rx_i.data, sew_q);
          received_d[rx_lane] = 1'b1;
        end
        if (!source_row_present || (send_lane_q == lane_count_t'(NrLanes) && &received_q)) begin
          accepted_d = '0;
          written_d  = '0;
          state_d    = Write;
        end
      end
      Write: begin
        accepted_d = accepted_q | (result_valid_o & result_ready_i);
        written_d  = written_q | (accepted_d & result_written_i);
        if (row_done) begin
          row_d      = row_q + 1;
          previous_d = current_q;
          phase_d    = ~phase_q;
          state_d    = Sync;
        end
      end
      default: state_d = Idle;
    endcase
  end

  always_ff @(posedge clk_i or negedge rst_ni) begin : p_registers
    if (!rst_ni) begin
      state_q       <= Idle;
      phase_q       <= 1'b0;
      row_q         <= '0;
      source_rows_q <= '0;
      dest_rows_q   <= '0;
      offset_rows_q <= '0;
      vl_q          <= '0;
      start_q       <= '0;
      offset_q      <= '0;
      write_limit_q <= '0;
      base_q        <= '0;
      sew_q         <= EW64;
      id_q          <= '0;
      down_q        <= 1'b0;
      vm_q          <= 1'b1;
      previous_q    <= '0;
      current_q     <= '0;
      received_q    <= '0;
      accepted_q    <= '0;
      written_q     <= '0;
      send_lane_q   <= '0;
    end else begin
      state_q       <= state_d;
      phase_q       <= phase_d;
      row_q         <= row_d;
      source_rows_q <= source_rows_d;
      dest_rows_q   <= dest_rows_d;
      offset_rows_q <= offset_rows_d;
      vl_q          <= vl_d;
      start_q       <= start_d;
      offset_q      <= offset_d;
      write_limit_q <= write_limit_d;
      base_q        <= base_d;
      sew_q         <= sew_d;
      id_q          <= id_d;
      down_q        <= down_d;
      vm_q          <= vm_d;
      previous_q    <= previous_d;
      current_q     <= current_d;
      received_q    <= received_d;
      accepted_q    <= accepted_d;
      written_q     <= written_d;
      send_lane_q   <= send_lane_d;
    end
  end
endmodule
