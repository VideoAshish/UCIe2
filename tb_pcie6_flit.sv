`timescale 1ns / 1ps

// ============================================================================
// Placeholder DUT: PCIe 6.0 FLIT Loopback & Status Controller
// Replace this module with your actual PCIe 6.0 Core / MAC RTL
// ============================================================================
module pcie6_flit_loopback_dut (
  pcie6_flit_if.mac_mp pcie_if
);
  import pcie6_pkg::*;

  // Simulate link up in PCIe 6.0 (64.0 GT/s, x16, FLIT mode enabled)
  always_ff @(posedge pcie_if.clk or negedge pcie_if.rst_n) begin
    if (!pcie_if.rst_n) begin
      pcie_if.ltssm_state      <= 6'h00; // Detect
      pcie_if.current_speed    <= 3'd1;  // Gen1
      pcie_if.negotiated_width <= 5'd16; // x16
      pcie_if.flit_mode_en     <= 1'b0;
      pcie_if.l0p_active       <= 1'b0;
      pcie_if.l0p_active_lanes <= 5'd16;
    end else begin
      pcie_if.ltssm_state      <= 6'h10; // L0 Active
      pcie_if.current_speed    <= 3'd6;  // 64.0 GT/s (PCIe 6.0)
      pcie_if.negotiated_width <= 5'd16; // x16
      pcie_if.flit_mode_en     <= 1'b1;  // Mandatory for Gen6
      pcie_if.l0p_active       <= 1'b0;
      pcie_if.l0p_active_lanes <= 5'd16;
    end
  end

  // Simple 1-cycle registered loopback from TX FLIT channel to RX FLIT channel
  assign pcie_if.tx_flit_ready = pcie_if.rx_flit_ready;

  always_ff @(posedge pcie_if.clk or negedge pcie_if.rst_n) begin
    if (!pcie_if.rst_n) begin
      pcie_if.rx_flit_valid     <= 1'b0;
      pcie_if.rx_flit_data      <= '0;
      pcie_if.rx_flit_beat      <= 2'd0;
      pcie_if.rx_flit_sop       <= 1'b0;
      pcie_if.rx_flit_eop       <= 1'b0;
      pcie_if.rx_flit_type      <= FLIT_TYPE_NOP;
      pcie_if.rx_tlp_start_vec  <= '0;
      pcie_if.rx_tlp_end_vec    <= '0;
      pcie_if.rx_flit_user      <= '0;
      pcie_if.rx_crc_err        <= 1'b0;
      pcie_if.rx_fec_uncorr_err <= 1'b0;
      pcie_if.rx_dlp_valid      <= 1'b0;
      pcie_if.rx_dlp_info       <= '0;
    end else begin
      if (pcie_if.rx_flit_ready) begin
        pcie_if.rx_flit_valid     <= pcie_if.tx_flit_valid;
        pcie_if.rx_flit_data      <= pcie_if.tx_flit_data;
        pcie_if.rx_flit_beat      <= pcie_if.tx_flit_beat;
        pcie_if.rx_flit_sop       <= pcie_if.tx_flit_sop;
        pcie_if.rx_flit_eop       <= pcie_if.tx_flit_eop;
        pcie_if.rx_flit_type      <= pcie_if.tx_flit_type;
        pcie_if.rx_tlp_start_vec  <= pcie_if.tx_tlp_start_vec;
        pcie_if.rx_tlp_end_vec    <= pcie_if.tx_tlp_end_vec;
        pcie_if.rx_flit_user      <= pcie_if.tx_flit_user;
        pcie_if.rx_crc_err        <= 1'b0;
        pcie_if.rx_fec_uncorr_err <= 1'b0;
      end

      // Loopback DLP Ack/Nak & Flow Control updates
      pcie_if.rx_dlp_valid <= pcie_if.tx_dlp_valid;
      pcie_if.rx_dlp_info  <= pcie_if.tx_dlp_info;
    end
  end
endmodule : pcie6_flit_loopback_dut


// ============================================================================
// Top-Level SystemVerilog Testbench
// ============================================================================
module tb_pcie6_flit;
  import pcie6_pkg::*;

  // 2.0 GHz clock (0.5 ns period) -> Standard for 512-bit PCIe 6.0 x16 (1024 Gbps)
  localparam real CLK_PERIOD = 0.5;

  logic clk;
  logic rst_n;

  // Instantiate the PCIe 6.0 FLIT Interface
  pcie6_flit_if #(
    .DATA_WIDTH(512),
    .USER_WIDTH(64)
  ) pcie6_vif (
    .clk   (clk),
    .rst_n (rst_n)
  );

  // Instantiate DUT
  pcie6_flit_loopback_dut dut (
    .pcie_if (pcie6_vif.mac_mp)
  );

  // 256-Byte FLIT Transaction Class for Stimulus & Scoreboarding
  class pcie6_flit_txn;
    rand flit_type_e       ftype;
    rand logic [511:0]     beats [0:3];      // 4 x 64B = 256B FLIT
    rand logic [3:0]       tlp_start [0:3];
    rand logic [3:0]       tlp_end   [0:3];
    rand logic [63:0]      user_meta;
    int                    flit_id;

    constraint c_valid_type {
      ftype inside {FLIT_TYPE_STANDARD, FLIT_TYPE_CONTROL, FLIT_TYPE_NOP};
    }

    function void display(string prefix = "");
      $display("[%0t ns] %s FLIT #%0d | Type: %s | Beat0[63:0]: 0x%016h | Beat3[511:448]: 0x%016h",
               $time, prefix, flit_id, ftype.name(), beats[0][63:0], beats[3][511:448]);
    endfunction
  endclass

  // Scoreboard Queue & Statistics
  pcie6_flit_txn expected_q[$];
  int total_flits_sent = 0;
  int total_flits_rcvd = 0;
  int error_count      = 0;

  // Clock Generation
  initial begin
    clk = 1'b0;
    forever #(CLK_PERIOD / 2.0) clk = ~clk;
  end

  // ==========================================================================
  // Task: Reset & Link Training Wait
  // ==========================================================================
  task automatic init_and_wait_link_up();
    rst_n                    = 1'b0;
    pcie6_vif.tx_flit_valid  = 1'b0;
    pcie6_vif.tx_flit_data   = '0;
    pcie6_vif.tx_flit_beat   = 2'd0;
    pcie6_vif.tx_flit_sop    = 1'b0;
    pcie6_vif.tx_flit_eop    = 1'b0;
    pcie6_vif.tx_flit_type   = FLIT_TYPE_NOP;
    pcie6_vif.tx_tlp_start_vec = '0;
    pcie6_vif.tx_tlp_end_vec   = '0;
    pcie6_vif.tx_flit_user   = '0;
    pcie6_vif.tx_dlp_valid   = 1'b0;
    pcie6_vif.tx_dlp_info    = '0;
    pcie6_vif.rx_flit_ready  = 1'b1;

    repeat (10) @(posedge clk);
    rst_n = 1'b1;
    $display("[%0t ns] Reset deasserted. Waiting for PCIe 6.0 Link Up...", $time);

    // Wait until speed == Gen6 (64.0 GT/s) and FLIT mode is active
    wait (pcie6_vif.current_speed == 3'd6 && pcie6_vif.flit_mode_en == 1'b1);
    @(posedge clk);
    $display("[%0t ns] Link Up! Speed: 64.0 GT/s (Gen6), Width: x%0d, FLIT Mode: Enabled",
             $time, pcie6_vif.negotiated_width);
  endtask

  // ==========================================================================
  // Task: Drive a single 256-Byte FLIT (4 beats x 512 bits)
  // ==========================================================================
  task automatic send_256b_flit(pcie6_flit_txn txn);
    expected_q.push_back(txn);

    for (int beat = 0; beat < 4; beat++) begin
      @(posedge clk);
      pcie6_vif.tx_flit_valid    <= 1'b1;
      pcie6_vif.tx_flit_data     <= txn.beats[beat];
      pcie6_vif.tx_flit_beat     <= beat[1:0];
      pcie6_vif.tx_flit_sop      <= (beat == 0);
      pcie6_vif.tx_flit_eop      <= (beat == 3);
      pcie6_vif.tx_flit_type     <= txn.ftype;
      pcie6_vif.tx_tlp_start_vec <= txn.tlp_start[beat];
      pcie6_vif.tx_tlp_end_vec   <= txn.tlp_end[beat];
      pcie6_vif.tx_flit_user     <= txn.user_meta;

      // Wait for ready handshake on this beat
      while (!pcie6_vif.tx_flit_ready) begin
        @(posedge clk);
      end
    end

    @(posedge clk);
    pcie6_vif.tx_flit_valid <= 1'b0;
    pcie6_vif.tx_flit_sop   <= 1'b0;
    pcie6_vif.tx_flit_eop   <= 1'b0;
    total_flits_sent++;
    txn.display("TX_DRV");
  endtask

  // ==========================================================================
  // Task: Send PCIe 6.0 Data Link Layer (DLP) Ack/Nak & Credit Update
  // ==========================================================================
  task automatic send_dlp_ack(input logic [11:0] seq_num, input logic [11:0] hdr_cred, input logic [15:0] data_cred);
    @(posedge clk);
    pcie6_vif.tx_dlp_valid                <= 1'b1;
    pcie6_vif.tx_dlp_info.ack_nak_seq_num <= seq_num;
    pcie6_vif.tx_dlp_info.ack_nak_valid   <= 1'b1;
    pcie6_vif.tx_dlp_info.is_nak          <= 1'b0; // ACK
    pcie6_vif.tx_dlp_info.vc_id           <= 3'd0;
    pcie6_vif.tx_dlp_info.fc_type         <= 2'b00; // Posted
    pcie6_vif.tx_dlp_info.hdr_fc_credits  <= hdr_cred;
    pcie6_vif.tx_dlp_info.data_fc_credits <= data_cred;

    @(posedge clk);
    pcie6_vif.tx_dlp_valid <= 1'b0;
    $display("[%0t ns] DLP ACK Sent: SeqNum=%0d, HdrCredits=%0d, DataCredits=%0d",
             $time, seq_num, hdr_cred, data_cred);
  endtask

  // ==========================================================================
  // Monitor & Scoreboard Process (RX FLIT Verification)
  // ==========================================================================
  initial begin
    pcie6_flit_txn rcvd_txn;
    pcie6_flit_txn exp_txn;
    int rx_beat_cnt = 0;

    forever begin
      @(posedge clk);
      if (rst_n && pcie6_vif.rx_flit_valid && pcie6_vif.rx_flit_ready) begin
        if (rx_beat_cnt == 0) begin
          rcvd_txn = new();
          if (!pcie6_vif.rx_flit_sop) begin
            $error("[%0t ns] RX Protocol Error: Expected SOP on beat 0!", $time);
            error_count++;
          end
        end

        rcvd_txn.beats[rx_beat_cnt]     = pcie6_vif.rx_flit_data;
        rcvd_txn.tlp_start[rx_beat_cnt] = pcie6_vif.rx_tlp_start_vec;
        rcvd_txn.tlp_end[rx_beat_cnt]   = pcie6_vif.rx_tlp_end_vec;
        rcvd_txn.ftype                  = pcie6_vif.rx_flit_type;
        rcvd_txn.user_meta              = pcie6_vif.rx_flit_user;

        // Check for CRC or FEC errors reported by PHY/MAC
        if (pcie6_vif.rx_crc_err || pcie6_vif.rx_fec_uncorr_err) begin
          $error("[%0t ns] RX Integrity Error: CRC_ERR=%b, FEC_UNCORR=%b",
                 $time, pcie6_vif.rx_crc_err, pcie6_vif.rx_fec_uncorr_err);
          error_count++;
        end

        if (rx_beat_cnt == 3) begin
          if (!pcie6_vif.rx_flit_eop) begin
            $error("[%0t ns] RX Protocol Error: Expected EOP on beat 3!", $time);
            error_count++;
          end

          // Compare against Scoreboard
          if (expected_q.size() == 0) begin
            $error("[%0t ns] Scoreboard Error: Unexpected RX FLIT received!", $time);
            error_count++;
          end else begin
            exp_txn = expected_q.pop_front();
            rcvd_txn.flit_id = exp_txn.flit_id;
            total_flits_rcvd++;

            for (int i = 0; i < 4; i++) begin
              if (rcvd_txn.beats[i] !== exp_txn.beats[i]) begin
                $error("[%0t ns] Data Mismatch on FLIT #%0d Beat %0d!\n  Exp: %h\n  Got: %h",


//===============================================================
//===============================================================
//===============================================================

  $time, exp_txn.flit_id, i, exp_txn.beats[i], rcvd_txn.beats[i]);
  error_count++;
  end
  end
  rcvd_txn.display("RX_MON");
  end
  rx_beat_cnt = 0;
  end else begin
  rx_beat_cnt++;
  end
  end
  end
  end
  // ==========================================================================
  // Main Test Stimulus Sequence
  // ==========================================================================
  initial begin
  pcie6_flit_txn txn;
  init_and_wait_link_up();
  // Test 1: Transmit 5 Standard 256-Byte FLITs back-to-back
  $display("\n--- Test 1: Sending 5 Randomized 256B Standard FLITs ---");
  for (int i = 0; i < 5; i++) begin
  txn = new();
  assert(txn.randomize() with { ftype == FLIT_TYPE_STANDARD; });
  txn.flit_id = i;
  send_256b_flit(txn);
  end
  // Test 2: Transmit DLP Ack and Flow Control Credit Update
  $display("\n--- Test 2: Sending PCIe 6.0 DLP Ack & Flow Control Update ---");
  send_dlp_ack(12'd4, 12'd32, 16'd256);
  // Test 3: Backpressure Stress Test (Toggle rx_flit_ready)
  $display("\n--- Test 3: Backpressure Stress Test ---");
  fork
  begin
  for (int i = 5; i < 8; i++) begin
  txn = new();
  assert(txn.randomize());
  txn.flit_id = i;
  send_256b_flit(txn);
  end
  end
  begin
  repeat (6) begin
  @(posedge clk);
  pcie6_vif.rx_flit_ready <= 1'b0;
  repeat (2) @(posedge clk);
  pcie6_vif.rx_flit_ready <= 1'b1;
  repeat (3) @(posedge clk);
  end
  end
  join
  // Wait for pipeline to drain
  repeat (20) @(posedge clk);
  // Final Verification Summary
  $display("\n=======================================================");
  $display(" PCIe 6.0 FLIT Testbench Summary");
  $display("=======================================================");
  $display(" Total 256B FLITs Sent : %0d", total_flits_sent);
  $display(" Total 256B FLITs Received : %0d", total_flits_rcvd);
  $display(" Total Errors : %0d", error_count);
  if (error_count == 0 && total_flits_sent == total_flits_rcvd)
  $display(" STATUS: PASS");
  else
  $display(" STATUS: FAIL");
  $display("=======================================================\n");
  $finish;
  end
  // Waveform Dumping (VCD/FSDB)
  initial begin
  $dumpfile("pcie6_flit_tb.vcd");
  $dumpvars(0, tb_pcie6_flit);
  end

endmodule : tb_pcie6_flit
