systemverilog
`timescale 1ns / 1ps

module tb_ucie_d2d_mpe;
    import ucie_mpe_pkg::*;

    // -------------------------------------------------------------------------
    // Parameters
    // -------------------------------------------------------------------------
    localparam int NUM_PROTOS = 4;
    localparam int DATA_WIDTH = 1024;
    localparam int WEIGHT_W   = 4;
    localparam real CLK_PERIOD = 1.0; // 1 GHz core clock (typical for 1024-bit UCIe 3.0)

    // -------------------------------------------------------------------------
    // Clock & Reset
    // -------------------------------------------------------------------------
    logic clk;
    logic rst_n;

    initial begin
        clk = 1'b0;
        forever #(CLK_PERIOD / 2.0) clk = ~clk;
    end

    // -------------------------------------------------------------------------
    // DUT Interconnect Signals
    // -------------------------------------------------------------------------
    ucie_mpe_mode_e                         cfg_mpe_mode;
    logic [NUM_PROTOS-1:0]                  cfg_proto_en;
    ucie_proto_id_e                         cfg_port_proto_id [NUM_PROTOS];
    logic [WEIGHT_W-1:0]                    cfg_proto_weight  [NUM_PROTOS];
    logic                                   link_active;

    // TX FDI Upstream
    logic [NUM_PROTOS-1:0]                  tx_fdi_lp_valid;
    logic [NUM_PROTOS-1:0]                  tx_fdi_lp_irdy;
    logic [NUM_PROTOS-1:0][DATA_WIDTH-1:0]  tx_fdi_lp_data;
    logic [NUM_PROTOS-1:0]                  tx_fdi_pl_trdy;

    // Adapter Internal TX -> RX Loopback
    logic                                   adp_valid;
    logic [DATA_WIDTH-1:0]                  adp_data;
    ucie_latopt_meta_t                      adp_meta;
    logic                                   adp_ready;

    // RX FDI Downstream
    logic [NUM_PROTOS-1:0]                  rx_fdi_pl_valid;
    logic [NUM_PROTOS-1:0][DATA_WIDTH-1:0]  rx_fdi_pl_data;
    logic [NUM_PROTOS-1:0]                  rx_fdi_pl_beat_idx;
    logic                                   err_unmapped_proto;
    logic                                   err_beat_seq;

    // -------------------------------------------------------------------------
    // Instantiate TX Multiprotocol Gateway MUX
    // -------------------------------------------------------------------------
    ucie_d2d_mpe_tx_mux #(
        .NUM_PROTOS (NUM_PROTOS),
        .DATA_WIDTH (DATA_WIDTH),
        .WEIGHT_W   (WEIGHT_W)
    ) u_tx_mux (
        .clk               (clk),
        .rst_n             (rst_n),
        .cfg_mpe_mode      (cfg_mpe_mode),
        .cfg_proto_en      (cfg_proto_en),
        .cfg_port_proto_id (cfg_port_proto_id),
        .cfg_proto_weight  (cfg_proto_weight),
        .link_active       (link_active),
        .fdi_lp_valid      (tx_fdi_lp_valid),
        .fdi_lp_irdy       (tx_fdi_lp_irdy),
        .fdi_lp_data       (tx_fdi_lp_data),
        .fdi_pl_trdy       (tx_fdi_pl_trdy),
        .adp_tx_valid      (adp_valid),
        .adp_tx_data       (adp_data),
        .adp_tx_meta       (adp_meta),
        .adp_tx_ready      (adp_ready)
    );

    // -------------------------------------------------------------------------
    // Instantiate RX Multiprotocol Gateway DEMUX (Looped back via adp_valid)
    // -------------------------------------------------------------------------
    ucie_d2d_mpe_rx_demux #(
        .NUM_PROTOS (NUM_PROTOS),
        .DATA_WIDTH (DATA_WIDTH)
    ) u_rx_demux (
        .clk                (clk),
        .rst_n              (rst_n),
        .cfg_proto_en       (cfg_proto_en),
        .cfg_port_proto_id  (cfg_port_proto_id),
        .adp_rx_valid       (adp_valid && adp_ready), // Fire only on accepted beats
        .adp_rx_data        (adp_data),
        .adp_rx_meta        (adp_meta),
        .fdi_pl_valid       (rx_fdi_pl_valid),
        .fdi_pl_data        (rx_fdi_pl_data),
        .fdi_pl_beat_idx    (rx_fdi_pl_beat_idx),
        .err_unmapped_proto (err_unmapped_proto),
        .err_beat_seq       (err_beat_seq)
    );

    // -------------------------------------------------------------------------
    // Traffic Generators & Scoreboard Counters
    // -------------------------------------------------------------------------
    int tx_flit_cnt [NUM_PROTOS];
    int rx_flit_cnt [NUM_PROTOS];
    int tx_beat_sel [NUM_PROTOS];
    int nop_flit_cnt;
    int total_errors;

    // Format 1024-bit payload with embedded metadata for self-checking:
    // [1023:992] = Port ID, [991:960] = Flit Number, [959:928] = Beat Index (0 or 1)
    function automatic logic [DATA_WIDTH-1:0] make_payload(int port, int flit_num, int beat);
        logic [DATA_WIDTH-1:0] vec;
        vec = '0;
        vec[1023:992] = port[31:0];
        vec[991:960]  = flit_num[31:0];
        vec[959:928]  = beat[31:0];
        vec[63:0]     = {32'hUC1E_3000, port[7:0], beat[7:0], flit_num[15:0]};
        return vec;
    endfunction

    // Update upstream payload on each accepted beat
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            for (int i = 0; i < NUM_PROTOS; i++) begin
                tx_flit_cnt[i] <= 0;
                tx_beat_sel[i] <= 0;
            end
        end else begin
            for (int i = 0; i < NUM_PROTOS; i++) begin
                if (tx_fdi_lp_valid[i] && tx_fdi_lp_irdy[i] && tx_fdi_pl_trdy[i]) begin
                    if (tx_beat_sel[i] == 0) begin
                        tx_beat_sel[i] <= 1;
                    end else begin
                        tx_beat_sel[i] <= 0;
                        tx_flit_cnt[i] <= tx_flit_cnt[i] + 1;
                    end
                end
            end
        end
    end

    always_comb begin
        for (int i = 0; i < NUM_PROTOS; i++) begin
            tx_fdi_lp_data[i] = make_payload(i, tx_flit_cnt[i], tx_beat_sel[i]);
        end
    end

    // -------------------------------------------------------------------------
    // Monitor & Self-Checking Assertions
    // -------------------------------------------------------------------------
    ucie_proto_id_e prev_beat0_proto;
    logic           checking_beat1;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            checking_beat1   <= 1'b0;
            prev_beat0_proto <= PROTO_NOP;
            nop_flit_cnt     <= 0;
            total_errors     <= 0;
            for (int i = 0; i < NUM_PROTOS; i++) rx_flit_cnt[i] <= 0;
        end else begin
            // 1. Check Adapter Interface Atomicity (Beat 0 -> Beat 1 must match protocol)
            if (adp_valid && adp_ready) begin
                if (!checking_beat1) begin
                    if (adp_meta.beat_idx !== 1'b0) begin
                        $error("[%0t] ERROR: Expected Beat 0, got Beat %0b", $time, adp_meta.beat_idx);
                        total_errors++;
                    end
                    prev_beat0_proto <= adp_meta.proto_id;
                    checking_beat1   <= 1'b1;
                end else begin
                    if (adp_meta.beat_idx !== 1'b1) begin
                        $error("[%0t] ERROR: Expected Beat 1, got Beat %0b", $time, adp_meta.beat_idx);
                        total_errors++;
                    end
                    if (adp_meta.proto_id !== prev_beat0_proto) begin
                        $error("[%0t] ERROR: Flit torn mid-transfer! Beat0=%s, Beat1=%s",
                               $time, prev_beat0_proto.name(), adp_meta.proto_id.name());
                        total_errors++;
                    end
                    if (adp_meta.is_nop) begin
                        nop_flit_cnt <= nop_flit_cnt + 1;
                    end
                    checking_beat1 <= 1'b0;
                end
            end

            // 2. Check RX DEMUX Output Integrity
            if (err_unmapped_proto || err_beat_seq) begin
                $error("[%0t] ERROR: RX DEMUX flagged error (unmapped=%0b, beat_seq=%0b)",
                       $time, err_unmapped_proto, err_beat_seq);
                total_errors++;
            end

            for (int i = 0; i < NUM_PROTOS; i++) begin
                if (rx_fdi_pl_valid[i]) begin
                    int rcv_port, rcv_flit, rcv_beat;
                    rcv_port = rx_fdi_pl_data[i][1023:992];
                    rcv_flit = rx_fdi_pl_data[i][991:960];
                    rcv_beat = rx_fdi_pl_data[i][959:928];

                    if (rcv_port !== i || rcv_beat !== rx_fdi_pl_beat_idx[i]) begin
                        $error("[%0t] ERROR: Data corruption on Port %0d! Got port=%0d, beat=%0d",
                               $time, i, rcv_port, rcv_beat);
                        total_errors++;
                    end

                    if (rx_fdi_pl_beat_idx[i] == 1'b1) begin
                        rx_flit_cnt[i] <= rx_flit_cnt[i] + 1;
                    end
                end
            end
        end
    end

    // -------------------------------------------------------------------------
    // Main Test Sequence
    // -------------------------------------------------------------------------
    initial begin
        // Initialize signals
        rst_n           = 1'b0;
        link_active     = 1'b0;
        cfg_mpe_mode    = MPE_ENHANCED;
        cfg_proto_en    = 4'b1111;
        tx_fdi_lp_valid = '0;
        tx_fdi_lp_irdy  = '0;
        adp_ready       = 1'b0;

        // Assign Protocols & DWRR QoS Weights (Total Weight = 1 + 2 + 4 + 3 = 10)
        cfg_port_proto_id[0] = PROTO_PCIE;      cfg_proto_weight[0] = 4'd1; // 10% BW
        cfg_port_proto_id[1] = PROTO_CXL_IO;    cfg_proto_weight[1] = 4'd2; // 20% BW
        cfg_port_proto_id[2] = PROTO_CXL_CACHE; cfg_proto_weight[2] = 4'd4; // 40% BW
        cfg_port_proto_id[3] = PROTO_CXL_MEM;   cfg_proto_weight[3] = 4'd3; // 30% BW

        repeat (5) @(posedge clk);
        rst_n = 1'b1;
Use code with caution.
repeat (3) @(posedge clk);
// Bring Link to ACTIVE
link_active = 1'b1;
adp_ready = 1'b1;
// ---------------------------------------------------------------------
// PHASE 1: DWRR Weighted Bandwidth Test (100 Flits = 200 Beats)
// All 4 protocols request continuously; expect exact 10 : 20 : 40 : 30 split
// ---------------------------------------------------------------------
$display("\n--- PHASE 1: Testing DWRR Bandwidth Allocation (Weights 1:2:4:3) ---");
tx_fdi_lp_valid = 4'b1111;
tx_fdi_lp_irdy = 4'b1111;
repeat (200) @(posedge clk);
tx_fdi_lp_valid = 4'b0000;
tx_fdi_lp_irdy = 4'b0000;
repeat (4) @(posedge clk);
$display("Granted Flits -> Port 0 (PCIe, W=1): %0d | Port 1 (CXL.io, W=2): %0d | Port 2 (CXL.cache, W=4): %0d | Port 3 (CXL.mem, W=3): %0d",
tx_flit_cnt[0], tx_flit_cnt[1], tx_flit_cnt[2], tx_flit_cnt[3]);
if (tx_flit_cnt[0] != 10 || tx_flit_cnt[1] != 20 ||
tx_flit_cnt[2] != 40 || tx_flit_cnt[3] != 30) begin
$error("DWRR Ratio Mismatch! Expected 10:20:40:30.");
total_errors++;
end else begin
$display("PASS: Exact DWRR bandwidth ratio verified.");
end
// ---------------------------------------------------------------------
// PHASE 2: Enhanced MPE NOP Injection Test (Idle Link)
// ---------------------------------------------------------------------
$display("\n--- PHASE 2: Testing Enhanced MPE 2-Beat NOP Injection ---");
nop_flit_cnt = 0;
repeat (10) @(posedge clk); // 10 cycles = 5 NOP flits
$display("Injected NOP Flits during idle: %0d", nop_flit_cnt);
if (nop_flit_cnt != 5) begin
$error("Expected 5 NOP flits during 10 idle cycles, got %0d", nop_flit_cnt);
total_errors++;
end else begin
$display("PASS: 2-beat NOP flits injected and stripped cleanly.");
end
// ---------------------------------------------------------------------
// PHASE 3: Randomized Backpressure & Dynamic Request Stress Test
// ---------------------------------------------------------------------
$display("\n--- PHASE 3: Randomized Traffic & Backpressure Stress Test ---");
for (int cyc = 0; cyc < 300; cyc++) begin
@(posedge clk);
adp_ready <= ($urandom_range(0, 99) < 75); // 75% ready probability
for (int p = 0; p < NUM_PROTOS; p++) begin
// Hold valid/irdy stable if mid-flit (Beat 1 pending)
if (tx_beat_sel[p] == 0) begin
tx_fdi_lp_valid[p] <= ($urandom_range(0, 99) < 60);
tx_fdi_lp_irdy[p] <= 1'b1;
end
end
end
// Drain remaining in-flight beats
tx_fdi_lp_valid = '0;
adp_ready = 1'b1;
repeat (10) @(posedge clk);
// ---------------------------------------------------------------------
// Final Summary
// ---------------------------------------------------------------------
$display("\n=======================================================");
$display("TOTAL RX FLITS RECEIVED: P0=%0d, P1=%0d, P2=%0d, P3=%0d",
rx_flit_cnt[0], rx_flit_cnt[1], rx_flit_cnt[2], rx_flit_cnt[3]);
if (total_errors == 0)
$display("TESTBENCH RESULT: ALL CHECKS PASSED (0 ERRORS)");
else
$display("TESTBENCH RESULT: FAILED WITH %0d ERRORS", total_errors);
$display("=======================================================\n");
$finish;
end
endmodule


/******************************************************************************
* 
##### Simulation Notes
##* **Compiling & Running:** Compatible with standard IEEE 1800-2017 simulators (VCS, Questa/ModelSim, Xcelium, Verilator `--binary`). Ensure `ucie_mpe_pkg.sv` is compiled first.
##* **FDI Stability Rule:** Notice in Phase 3 that `tx_fdi_lp_valid[p]` is held asserted while `tx_beat_sel[p] == 1`—per the UCIe FDI specification, once a protocol layer starts a multi-beat flit (`Beat 0`), it must not deassert `lp_valid`/`lp_irdy` until the full 256B flit (`Beat 1`) completes.
##
##<FollowUp>
##Would you like to add **SVA protocol assertions** (`bind` module) to enforce FDI handshake stability and 2-beat atomicity during formal or dynamic simulation?
##</FollowUp>

**********************************************************************/
