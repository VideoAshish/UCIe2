`timescale 1ns / 1ps

package pcie6_pkg;

  // PCIe 6.0 Core Parameters
  parameter int FLIT_BYTES      = 256;
  parameter int FLIT_BITS       = FLIT_BYTES * 8; // 2048 bits per FLIT
  parameter int DATA_WIDTH      = 512;            // 64 Bytes per beat (4 beats per 256B FLIT)
  parameter int NUM_SLOTS       = 4;              // 4 x 64B slots per 256B FLIT
  parameter int DLP_BYTES       = 6;              // Data Link Layer Payload (6B in PCIe 6.0)
  parameter int CRC_BYTES       = 8;              // 64-bit CRC per 256B FLIT
  parameter int FEC_BYTES       = 6;              // 3-way interleaved FEC bytes per FLIT

  // PCIe 6.0 FLIT Types (Encoded in FLIT Header)
  typedef enum logic [2:0] {
    FLIT_TYPE_NOP        = 3'b000,
    FLIT_TYPE_STANDARD   = 3'b001, // Carries TLPs + DLP + CRC + FEC
    FLIT_TYPE_CONTROL    = 3'b010, // Link management / Ack-Nak / Flow Control
    FLIT_TYPE_VENDOR     = 3'b111
  } flit_type_e;

  // Data Link Layer Control / Ack-Nak Structure (6 Bytes = 48 bits)
  typedef struct packed {
    logic [11:0] ack_nak_seq_num;
    logic        ack_nak_valid;
    logic        is_nak;          // 0 = ACK, 1 = NAK
    logic [2:0]  vc_id;           // Virtual Channel ID
    logic [1:0]  fc_type;         // Posted, Non-Posted, Completion
    logic [11:0] hdr_fc_credits;
    logic [15:0] data_fc_credits;
  } pcie6_dlp_t;

endpackage : pcie6_pkg


interface pcie6_flit_if #(
  parameter int DATA_WIDTH = pcie6_pkg::DATA_WIDTH, // Default 512-bit (64B/cycle)
  parameter int USER_WIDTH = 64
)(
  input logic clk,
  input logic rst_n
);
  import pcie6_pkg::*;

  // =========================================================================
  // 1. Transmit (TX) FLIT Streaming Channel (Transaction Layer -> Link/PHY)
  // =========================================================================
  logic [DATA_WIDTH-1:0]    tx_flit_data;       // 64B beat of the 256B FLIT
  logic [1:0]               tx_flit_beat;       // Beat index (0 to 3 for 256B FLIT)
  logic                     tx_flit_sop;        // Start of 256B FLIT (Beat 0)
  logic                     tx_flit_eop;        // End of 256B FLIT (Beat 3)
  flit_type_e               tx_flit_type;       // Standard, Control, or NOP FLIT
  logic [3:0]               tx_tlp_start_vec;   // Byte/DWORD start markers for packed TLPs
  logic [3:0]               tx_tlp_end_vec;     // End markers for packed TLPs
  logic [USER_WIDTH-1:0]    tx_flit_user;       // Sideband / parity / debug metadata
  logic                     tx_flit_valid;
  logic                     tx_flit_ready;

  // =========================================================================
  // 2. Receive (RX) FLIT Streaming Channel (PHY/Link -> Transaction Layer)
  // =========================================================================
  logic [DATA_WIDTH-1:0]    rx_flit_data;
  logic [1:0]               rx_flit_beat;
  logic                     rx_flit_sop;
  logic                     rx_flit_eop;
  flit_type_e               rx_flit_type;
  logic [3:0]               rx_tlp_start_vec;
  logic [3:0]               rx_tlp_end_vec;
  logic                     rx_crc_err;         // 64-bit FLIT CRC check failed
  logic                     rx_fec_uncorr_err;  // FEC uncorrectable error flag
  logic [USER_WIDTH-1:0]    rx_flit_user;
  logic                     rx_flit_valid;
  logic                     rx_flit_ready;

  // =========================================================================
  // 3. PCIe 6.0 Data Link Layer (DLP) & Flow Control Sideband
  // =========================================================================
  pcie6_dlp_t               tx_dlp_info;
  logic                     tx_dlp_valid;

  pcie6_dlp_t               rx_dlp_info;
  logic                     rx_dlp_valid;

  // =========================================================================
  // 4. Physical Layer / LTSSM & PAM4 Status Signals
  // =========================================================================
  logic [5:0]               ltssm_state;        // Current LTSSM state
  logic [2:0]               current_speed;      // 3'd6 = 64.0 GT/s (PCIe 6.0)
  logic [4:0]               negotiated_width;   // x1, x2, x4, x8, x16
  logic                     flit_mode_en;       // High when operating in 256B FLIT mode
  logic                     l0p_active;         // PCIe 6.0 L0p low-power link width scaling active
  logic [4:0]               l0p_active_lanes;   // Active lanes during L0p partial width

  // =========================================================================
  // Modports
  // =========================================================================

  // Transaction Layer / Controller Core Modport
  modport core_mp (
    input  clk, rst_n,
    // TX
    output tx_flit_data, tx_flit_beat, tx_flit_sop, tx_flit_eop,
           tx_flit_type, tx_tlp_start_vec, tx_tlp_end_vec,
           tx_flit_user, tx_flit_valid,
    input  tx_flit_ready,
    // RX
    input  rx_flit_data, rx_flit_beat, rx_flit_sop, rx_flit_eop,
           rx_flit_type, rx_tlp_start_vec, rx_tlp_end_vec,
           rx_crc_err, rx_fec_uncorr_err, rx_flit_user, rx_flit_valid,
    output rx_flit_ready,
    // DLP & Status
    output tx_dlp_info, tx_dlp_valid,
    input  rx_dlp_info, rx_dlp_valid,
    input  ltssm_state, current_speed, negotiated_width,
           flit_mode_en, l0p_active, l0p_active_lanes
  );

  // Data Link / MAC / PIPE Interface Modport
  modport mac_mp (
    input  clk, rst_n,
    // TX
    input  tx_flit_data, tx_flit_beat, tx_flit_sop, tx_flit_eop,
           tx_flit_type, tx_tlp_start_vec, tx_tlp_end_vec,
           tx_flit_user, tx_flit_valid,
    output tx_flit_ready,
    // RX
    output rx_flit_data, rx_flit_beat, rx_flit_sop, rx_flit_eop,
           rx_flit_type, rx_tlp_start_vec, rx_tlp_end_vec,
           rx_crc_err, rx_fec_uncorr_err, rx_flit_user, rx_flit_valid,
    input  rx_flit_ready,
    // DLP & Status
    input  tx_dlp_info, tx_dlp_valid,
    output rx_dlp_info, rx_dlp_valid,
    output ltssm_state, current_speed, negotiated_width,
           flit_mode_en, l0p_active, l0p_active_lanes
  );

  // =========================================================================
  // Basic Protocol Assertions (SVA)
  // =========================================================================
  `ifndef SYNTHESIS
    // Ensure SOP aligns with beat 0 and EOP aligns with beat 3
    property p_flit_sop_beat0;
      @(posedge clk) disable iff (!rst_n)
      (tx_flit_valid && tx_flit_sop) |-> (tx_flit_beat == 2'd0);
    endproperty
    assert property (p_flit_sop_beat0)
      else $error("PCIe 6.0 Protocol Error: tx_flit_sop asserted when tx_flit_beat != 0");

    property p_flit_eop_beat3;
      @(posedge clk) disable iff (!rst_n)
      (tx_flit_valid && tx_flit_eop) |-> (tx_flit_beat == 2'd3);
    endproperty
    assert property (p_flit_eop_beat3)
      else $error("PCIe 6.0 Protocol Error: tx_flit_eop asserted when tx_flit_beat != 3");

    // Verify FLIT mode is active at 64.0 GT/s
    property p_gen6_requires_flit;
      @(posedge clk) disable iff (!rst_n)
      (current_speed == 3'd6) |-> flit_mode_en;
    endproperty
    assert property (p_gen6_requires_flit)
      else $error("PCIe 6.0 Protocol Error: 64.0 GT/s active without flit_mode_en");
  `endif

endinterface : pcie6_flit_if

