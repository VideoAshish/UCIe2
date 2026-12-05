module ucie_d2d_mpe_tx_mux
    import ucie_mpe_pkg::*;
#(
    parameter int NUM_PROTOS = 4,
    parameter int FLIT_WIDTH = 256  // 256-bit per beat (e.g., 1 beat for 256B flit on 32B/clk bus)
)(
    input  logic                                   clk,
    input  logic                                   rst_n,

    // Sideband Negotiated Configuration
    input  ucie_mpe_mode_e                         cfg_mpe_mode,
    input  logic [NUM_PROTOS-1:0]                  cfg_proto_en,
    input  ucie_proto_id_e                         cfg_port_proto_id [NUM_PROTOS],
    input  logic                                   link_active,       // Adapter LTSM is in ACTIVE state

    // Upstream Protocol Layer FDI TX Interfaces (From Protocol Stacks)
    input  logic [NUM_PROTOS-1:0]                  fdi_lp_valid,
    input  logic [NUM_PROTOS-1:0]                  fdi_lp_irdy,
    input  logic [NUM_PROTOS-1:0][FLIT_WIDTH-1:0]  fdi_lp_data,
    input  logic [NUM_PROTOS-1:0]                  fdi_lp_sop,        // Start of Flit
    input  logic [NUM_PROTOS-1:0]                  fdi_lp_eop,        // End of Flit
    output logic [NUM_PROTOS-1:0]                  fdi_pl_trdy,

    // Downstream D2D Adapter Internal Framing / CRC / Retry Engine Interface
    output logic                                   adp_tx_valid,
    output logic [FLIT_WIDTH-1:0]                  adp_tx_data,
    output ucie_proto_id_e                         adp_tx_proto_id,
    output logic                                   adp_tx_sop,
    output logic                                   adp_tx_eop,
    input  logic                                   adp_tx_ready
);

    logic [NUM_PROTOS-1:0] req_vec;
    logic [NUM_PROTOS-1:0] grant_vec;
    logic [NUM_PROTOS-1:0] rr_mask;
    logic                  flit_in_progress;
    logic [NUM_PROTOS-1:0] locked_grant;

    // Mask disabled protocols and require both lp_valid and lp_irdy per UCIe FDI spec
    assign req_vec = fdi_lp_valid & fdi_lp_irdy & cfg_proto_en;

    // -------------------------------------------------------------------------
    // Flit-Atomic Arbitration (Locks grant between SOP and EOP for multi-beat flits)
    // -------------------------------------------------------------------------
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            flit_in_progress <= 1'b0;
            locked_grant     <= '0;
        end else if (adp_tx_ready && (|grant_vec)) begin
            if (|(grant_vec & fdi_lp_sop) && !(|(grant_vec & fdi_lp_eop))) begin
                flit_in_progress <= 1'b1;
                locked_grant     <= grant_vec;
            end else if (|(grant_vec & fdi_lp_eop)) begin
                flit_in_progress <= 1'b0;
                locked_grant     <= '0;
            end
        end
    end

    // -------------------------------------------------------------------------
    // Round-Robin / Fixed Time-Slot Arbiter
    // -------------------------------------------------------------------------
    logic [NUM_PROTOS-1:0] masked_req;
    logic [NUM_PROTOS-1:0] raw_grant;

    assign masked_req = req_vec & rr_mask;

    always_comb begin
        raw_grant = '0;
        if (|masked_req) begin
            for (int i = 0; i < NUM_PROTOS; i++) begin
                if (masked_req[i]) begin
                    raw_grant[i] = 1'b1;
                    break;
                end
            end
        end else if (|req_vec) begin
            for (int i = 0; i < NUM_PROTOS; i++) begin
                if (req_vec[i]) begin
                    raw_grant[i] = 1'b1;
                    break;
                end
            end
        end
    end

    // Select active grant based on MPE mode and flit lock state
    always_comb begin
        if (!link_active || (cfg_mpe_mode == MPE_DISABLED)) begin
            // In single-protocol mode, only port 0 is active
            grant_vec = { {(NUM_PROTOS-1){1'b0}}, req_vec[0] };
        end else if (flit_in_progress) begin
            grant_vec = locked_grant;
        end else begin
            grant_vec = raw_grant;
        end
    end

    // Update Round-Robin pointer on flit completion
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rr_mask <= '1;
        end else if (adp_tx_ready && (|grant_vec) && (|(grant_vec & fdi_lp_eop))) begin
            // Shift mask to prioritize ports after the current winner
            for (int i = 0; i < NUM_PROTOS; i++) begin
                if (grant_vec[i]) begin
                    rr_mask <= ~((1 << (i + 1)) - 1);
                end
            end
        end
    end

    // -------------------------------------------------------------------------
    // Output MUX & Enhanced MPE NOP Interleaving
    // -------------------------------------------------------------------------
    always_comb begin
        fdi_pl_trdy     = '0;
        adp_tx_valid    = 1'b0;
        adp_tx_data     = '0;
        adp_tx_proto_id = PROTO_NOP;
        adp_tx_sop      = 1'b0;
        adp_tx_eop      = 1'b0;

        if (link_active) begin
            if (|grant_vec) begin
                adp_tx_valid = 1'b1;
                for (int i = 0; i < NUM_PROTOS; i++) begin
                    if (grant_vec[i]) begin
                        fdi_pl_trdy[i]  = adp_tx_ready;
                        adp_tx_data     = fdi_lp_data[i];
                        adp_tx_proto_id = cfg_port_proto_id[i];
                        adp_tx_sop      = fdi_lp_sop[i];
                        adp_tx_eop      = fdi_lp_eop[i];
                    end
                end
            end else if (cfg_mpe_mode == MPE_ENHANCED) begin
                // Insert NOP flit when no protocol stack has data ready in Enhanced MPE
                adp_tx_valid    = 1'b1;
                adp_tx_data     = '0;
                adp_tx_proto_id = PROTO_NOP;
                adp_tx_sop      = 1'b1;
                adp_tx_eop      = 1'b1;
            end
        end
    end

endmodule

