systemverilog
`timescale 1ns/1ps

module tb_ucie_d2d_mpe_gateway;
    import ucie_mpe_pkg::*;

    // Parameters matching the DUT
    localparam int NUM_PROTOS = 4;
    localparam int DATA_WIDTH = 1024;
    localparam int WEIGHT_W   = 4;
    localparam time CLK_PERIOD = 1.0ns; // 1 GHz core clock (typical for 1024b UCIe 3.0 64GT/s x64)

    // Clock & Reset
    logic clk;
    logic rst_n;

    // Configuration Signals
    ucie_mpe_mode_e        cfg_mpe_mode;
    logic [NUM_PROTOS-1:0] cfg_proto_en;
    ucie_proto_id_e        cfg_port_proto_id [NUM_PROTOS];
    logic [WEIGHT_W-1:0]   cfg_proto_weight  [NUM_PROTOS];
    logic                  link_active;

    // Upstream TX FDI Signals (Stimulus -> TX MUX)
    logic [NUM_PROTOS-1:0]                  tx_fdi_lp_valid;
    logic [NUM_PROTOS-1:0]                  tx_fdi_lp_irdy;
    logic [NUM_PROTOS-1:0][DATA_WIDTH-1:0]  tx_fdi_lp_data;
    logic [NUM_PROTOS-1:0]                  tx_fdi_pl_trdy;

    // Adapter Loopback Bus (TX MUX -> RX DEMUX)
    logic                                   adp_valid;
    logic [DATA_WIDTH-1:0]                  adp_data;
    ucie_latopt_meta_t                      adp_meta;
    logic                                   adp_ready;

    // Downstream RX FDI Signals (RX DEMUX -> Scoreboard)
    logic [NUM_PROTOS-1:0]                  rx_fdi_pl_valid;
    logic [NUM_PROTOS-1:0][DATA_WIDTH-1:0]  rx_fdi_pl_data;
    logic [NUM_PROTOS-1:0]                  rx_fdi_pl_beat_idx;
    logic                                   err_unmapped_proto;
    logic                                   err_beat_seq;

    // Statistics & Verification Counters
    int tx_flit_count [NUM_PROTOS];
    int rx_flit_count [NUM_PROTOS];
    int nop_flit_count;
    int error_count;

    // -------------------------------------------------------------------------
    // Clock Generation
    // -------------------------------------------------------------------------
    initial begin
        clk = 1'b0;
        forever #(CLK_PERIOD/2) clk = ~clk;
    end

    // -------------------------------------------------------------------------
    // DUT Instantiations (TX MUX -> Loopback -> RX DEMUX)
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

    ucie_d2d_mpe_rx_demux #(
        .NUM_PROTOS (NUM_PROTOS),
        .DATA_WIDTH (DATA_WIDTH)
    ) u_rx_demux (
        .clk                (clk),
        .rst_n              (rst_n),
        .cfg_proto_en       (cfg_proto_en),
        .cfg_port_proto_id  (cfg_port_proto_id),
        .adp_rx_valid       (adp_valid && adp_ready), // Gate valid with ready for loopback
        .adp_rx_data        (adp_data),
        .adp_rx_meta        (adp_meta),
        .fdi_pl_valid       (rx_fdi_pl_valid),
        .fdi_pl_data        (rx_fdi_pl_data),
        .fdi_pl_beat_idx    (rx_fdi_pl_beat_idx),
        .err_unmapped_proto (err_unmapped_proto),
        .err_beat_seq       (err_beat_seq)
    );

    // -------------------------------------------------------------------------
    // Concurrent Protocol & 2-Beat Atomicity Checker
    // -------------------------------------------------------------------------
    ucie_proto_id_e prev_beat0_proto;
    logic           prev_beat0_nop;
    logic           in_beat1;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            in_beat1         <= 1'b0;
            prev_beat0_proto <= PROTO_NOP;
            prev_beat0_nop   <= 1'b0;
            nop_flit_count   <= 0;
        end else if (link_active && adp_valid && adp_ready) begin
            if (!in_beat1) begin
                // Verify Beat 0 starts cleanly
                if (adp_meta.beat_idx !== 1'b0) begin
                    $error("[%0t] ATOMICITY ERROR: Expected beat_idx=0, got %0b", $time, adp_meta.beat_idx);
                    error_count++;
                end
                prev_beat0_proto <= adp_meta.proto_id;
                prev_beat0_nop   <= adp_meta.is_nop;
                in_beat1         <= 1'b1;
            end else begin
                // Verify Beat 1 belongs to the exact same protocol/NOP as Beat 0
                if (adp_meta.beat_idx !== 1'b1) begin
                    $error("[%0t] ATOMICITY ERROR: Expected beat_idx=1, got %0b", $time, adp_meta.beat_idx);
                    error_count++;
                end
                if (adp_meta.proto_id !== prev_beat0_proto || adp_meta.is_nop !== prev_beat0_nop) begin
                    $error("[%0t] FLIT TEAR ERROR: Beat 0 was %s (NOP=%0b), Beat 1 switched to %s (NOP=%0b)!",
                           $time, prev_beat0_proto.name(), prev_beat0_nop,
                           adp_meta.proto_id.name(), adp_meta.is_nop);
                    error_count++;
                end
                if (adp_meta.is_nop) begin
                    nop_flit_count++;
                end
                in_beat1 <= 1'b0;
            end
        end

        // Monitor RX DEMUX error flags
        if (rst_n && (err_unmapped_proto || err_beat_seq)) begin
            $error("[%0t] RX DEMUX ERROR: unmapped=%0b, beat_seq=%0b", $time, err_unmapped_proto, err_beat_seq);
            error_count++;
        end
    end

    // -------------------------------------------------------------------------
    // Upstream Protocol Traffic Generators (4 Independent Stacks)
    // -------------------------------------------------------------------------
    logic traffic_enable;
    logic mid_flit_drop_test; // Forces a stack to drop valid mid-flit to test TX atomicity

    genvar p;
    generate
        for (p = 0; p < NUM_PROTOS; p++) begin : gen_proto_drivers
            logic [31:0] pkt_seq;
            logic        driver_beat;

            always_ff @(posedge clk or negedge rst_n) begin
                if (!rst_n) begin
                    tx_fdi_lp_valid[p] <= 1'b0;
                    tx_fdi_lp_irdy[p]  <= 1'b0;
                    tx_fdi_lp_data[p]  <= '0;
                    pkt_seq            <= '0;
                    driver_beat        <= 1'b0;
                    tx_flit_count[p]   <= 0;
                end else if (traffic_enable && cfg_proto_en[p]) begin
                    // Drive 2-beat 256B flit payload tagged with Port ID, Sequence #, and Beat Index
                    tx_fdi_lp_valid[p] <= 1'b1;
                    tx_fdi_lp_irdy[p]  <= 1'b1;
                    tx_fdi_lp_data[p]  <= { {(DATA_WIDTH-68){1'b0}},
                                            4'(p),               // [67:64] Port ID
                                            pkt_seq,             // [63:32] Flit Sequence Number
                                            31'd0, driver_beat   // [31:0]  Beat Index (0 or 1)
                                          };

                    // Advance on handshake
                    if (tx_fdi_lp_valid[p] && tx_fdi_lp_irdy[p] && tx_fdi_pl_trdy[p]) begin
                        if (driver_beat == 1'b0) begin
                            driver_beat <= 1'b1;
                            // Optional stress test: Port 0 attempts to deassert valid after Beat 0
                            if (mid_flit_drop_test && (p == 0)) begin
                                tx_fdi_lp_valid[p] <= 1'b0;
                                tx_fdi_lp_irdy[p]  <= 1'b0;
                            end
                        end else begin
                            driver_beat      <= 1'b0;
                            pkt_seq          <= pkt_seq + 1;
                            tx_flit_count[p] <= tx_flit_count[p] + 1;
                        end
                    end
                end else begin
                    tx_fdi_lp_valid[p] <= 1'b0;
                    tx_fdi_lp_irdy[p]  <= 1'b0;
                end
            end

            // RX Scoreboard & Payload Integrity Check
            logic [31:0] exp_rx_seq;
            logic        exp_rx_beat;

            always_ff @(posedge clk or negedge rst_n) begin
                if (!rst_n) begin
                    exp_rx_seq       <= '0;
                    exp_rx_beat      <= 1'b0;
                    rx_flit_count[p] <= 0;
                end else if (rx_fdi_pl_valid[p]) begin
                    if (rx_fdi_pl_beat_idx[p] !== exp_rx_beat) begin
                        $error("[%0t] RX Port %0d Beat Mismatch: exp %0b, got %0b",
                               $time, p, exp_rx_beat, rx_fdi_pl_beat_idx[p]);
                        error_count++;
                    end
                    if (rx_fdi_pl_data[p][67:64] !== 4'(p) || rx_fdi_pl_data[p][31:0] !== {31'd0, exp_rx_beat}) begin
                        $error("[%0t] RX Port %0d Data Corruption: got header %h",
                               $time, p, rx_fdi_pl_data[p][67:0]);
                        error_count++;
                    end

                    if (exp_rx_beat == 1'b0) begin
                        exp_rx_beat <= 1'b1;
                    end else begin
                        exp_rx_beat      <= 1'b0;
                        exp_rx_seq       <= exp_rx_seq + 1;
                        rx_flit_count[p] <= rx_flit_count[p] + 1;
                    end
                end

end
end
endgenerate
// -------------------------------------------------------------------------
// Main Test Sequence
// -------------------------------------------------------------------------
initial begin
// Initialize
rst_n = 1'b0;
link_active = 1'b0;
traffic_enable = 1'b0;
mid_flit_drop_test = 1'b0;
adp_ready = 1'b0;
error_count = 0;
// Configure 4 Protocol Stacks with Weighted QoS (Ratio 8 : 4 : 3 : 1 = 16 total)
// Port 0: CXL.cache (50.0% BW)
// Port 1: CXL.mem (25.0% BW)
// Port 2: PCIe (18.75% BW)
// Port 3: Streaming (6.25% BW)
cfg_mpe_mode = MPE_ENHANCED;
cfg_proto_en = 4'b1111;
cfg_port_proto_id[0] = PROTO_CXL_CACHE; cfg_proto_weight[0] = 4'd8;
cfg_port_proto_id[1] = PROTO_CXL_MEM; cfg_proto_weight[1] = 4'd4;
cfg_port_proto_id[2] = PROTO_PCIE; cfg_proto_weight[2] = 4'd3;
cfg_port_proto_id[3] = PROTO_STREAMING; cfg_proto_weight[3] = 4'd1;
repeat (10) @(posedge clk);
rst_n = 1'b1;
repeat (5) @(posedge clk);
// ---------------------------------------------------------------------
// TEST 1: Enhanced MPE Idle NOP Injection (Link Active, No Traffic)
// ---------------------------------------------------------------------
$display("\n--- TEST 1: Enhanced MPE 2-Beat NOP Injection ---");
link_active = 1'b1;
adp_ready = 1'b1;
repeat (20) @(posedge clk); // Should generate 10 complete 2-beat NOP flits
if (nop_flit_count != 10) begin
$error("TEST 1 FAILED: Expected 10 NOP flits, observed %0d", nop_flit_count);
error_count++;
end else begin
$display("TEST 1 PASSED: Observed %0d atomic 2-beat NOP flits.", nop_flit_count);
end
// ---------------------------------------------------------------------
// TEST 2: DWRR Weighted Bandwidth Allocation (100% Saturated Load)
// ---------------------------------------------------------------------
$display("\n--- TEST 2: DWRR QoS Bandwidth Allocation (Weights 8:4:3:1) ---");
traffic_enable = 1'b1;
adp_ready = 1'b1;
// Run for exactly 1600 flits = 3200 clock cycles (100 complete DWRR rounds of 16 flits)
repeat (3200) @(posedge clk);
traffic_enable = 1'b0;
repeat (10) @(posedge clk);
$display("Transmitted Flits -> Port 0 (W=8): %0d | Port 1 (W=4): %0d | Port 2 (W=3): %0d | Port 3 (W=1): %0d",
tx_flit_count[0], tx_flit_count[1], tx_flit_count[2], tx_flit_count[3]);
// Expect exact 800 : 400 : 300 : 100 split (+/- 1 flit boundary tolerance)
if ((tx_flit_count[0] inside {[799:801]}) &&
(tx_flit_count[1] inside {[399:401]}) &&
(tx_flit_count[2] inside {[299:301]}) &&
(tx_flit_count[3] inside {[99:101]})) begin
$display("TEST 2 PASSED: DWRR bandwidth matches configured 8:4:3:1 weights.");
end else begin
$error("TEST 2 FAILED: Bandwidth allocation deviated from 800:400:300:100.");
error_count++;
end
// ---------------------------------------------------------------------
// TEST 3: Random Downstream RDI/Adapter Backpressure & Flit Atomicity
// ---------------------------------------------------------------------
$display("\n--- TEST 3: Random Adapter Backpressure Stress Test ---");
traffic_enable = 1'b1;
repeat (500) begin
@(posedge clk);
adp_ready <= ($urandom_range(0, 99) < 70); // 70% ready duty cycle
end
adp_ready = 1'b1;
traffic_enable = 1'b0;
repeat (10) @(posedge clk);
// Verify TX and RX counts match 1:1 across all ports
for (int i = 0; i < NUM_PROTOS; i++) begin
if (tx_flit_count[i] !== rx_flit_count[i]) begin
$error("TEST 3 FAILED on Port %0d: TX flits (%0d) != RX flits (%0d)",
i, tx_flit_count[i], rx_flit_count[i]);
error_count++;
end
end
if (error_count == 0) begin
$display("TEST 3 PASSED: Zero torn flits and 100%% TX-to-RX integrity under backpressure.");
end
// ---------------------------------------------------------------------
// Final Summary
// ---------------------------------------------------------------------
$display("\n====================================================");
if (error_count == 0)
$display("ALL TESTS PASSED SUCCESSFULLY!");
else
$display("SIMULATION FAILED WITH %0d ERRORS.", error_count);
$display("====================================================\n");
$finish;
end
endmodule




/************************************************************************************

### What This Testbench Verifies
1. **Enhanced MPE NOP Insertion (Test 1):** Confirms that when `link_active` is asserted and no protocol stacks have data (`fdi_lp_valid == 0`), the TX MUX continuously emits complete **2-beat `PROTO_NOP` flits** and the RX DEMUX cleanly filters them out without asserting `fdi_pl_valid`.
2. **Exact DWRR Bandwidth Split (Test 2):** Configures ports 0–3 (`CXL.cache`, `CXL.mem`, `PCIe`, `Streaming`) with weights `8 : 4 : 3 : 1`. Under 100% saturation over 3,200 cycles (1,600 256B flits), it verifies the output split matches `800 : 400 : 300 : 100` flits.
3. **2-Beat Flit Atomicity Under Backpressure (Test 3):** Randomizes `adp_tx_ready` while continuously checking that `beat_idx` strictly alternates `0 -> 1` and `proto_id` never changes between `Beat 0` and `Beat 1`.

<FollowUp>
Would you like to add **SystemVerilog Assertions (SVA)** to formally bind onto the TX/RX interfaces, or implement **FDI credit return (`pl_credits`)** handling next?
</FollowUp>

*******************************************************************/


