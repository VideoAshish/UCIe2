module ucie_d2d_mpe_tx_mux
    import ucie_mpe_pkg::*;
#(
    parameter int NUM_PROTOS = 4,
    parameter int DATA_WIDTH = 1024, // 128B per beat -> 2 beats per 256B Latency-Opt Flit
    parameter int WEIGHT_W   = 4     // 1 to 15 flits per QoS service round
)(
    input  logic                                   clk,
    input  logic                                   rst_n,

    // Sideband Negotiated Configuration & QoS Weights
    input  ucie_mpe_mode_e                         cfg_mpe_mode,
    input  logic [NUM_PROTOS-1:0]                  cfg_proto_en,
    input  ucie_proto_id_e                         cfg_port_proto_id [NUM_PROTOS],
    input  logic [WEIGHT_W-1:0]                    cfg_proto_weight  [NUM_PROTOS],
    input  logic                                   link_active,

    // Upstream Protocol Layer FDI TX Interfaces (1024-bit per beat)
    input  logic [NUM_PROTOS-1:0]                  fdi_lp_valid,
    input  logic [NUM_PROTOS-1:0]                  fdi_lp_irdy,
    input  logic [NUM_PROTOS-1:0][DATA_WIDTH-1:0]  fdi_lp_data,
    output logic [NUM_PROTOS-1:0]                  fdi_pl_trdy,

    // Downstream D2D Adapter 256B Latency-Optimized Framing / CRC Engine
    output logic                                   adp_tx_valid,
    output logic [DATA_WIDTH-1:0]                  adp_tx_data,
    output ucie_latopt_meta_t                      adp_tx_meta,
    input  logic                                   adp_tx_ready
);

    // -------------------------------------------------------------------------
    // Internal Signals
    // -------------------------------------------------------------------------
    logic [NUM_PROTOS-1:0] req_vec;
    logic [NUM_PROTOS-1:0] active_req;
    logic [NUM_PROTOS-1:0] grant_vec;
    logic [NUM_PROTOS-1:0] locked_grant;
    logic                  beat_phase;   // 0 = Beat 0 (Lower 128B), 1 = Beat 1 (Upper 128B)

    // DWRR QoS Credits & Pointer
    logic [WEIGHT_W:0]     qos_credits [NUM_PROTOS];
    logic [NUM_PROTOS-1:0] has_credit;
    logic [NUM_PROTOS-1:0] rr_mask;
    logic                  need_replenish;

    assign req_vec = fdi_lp_valid & fdi_lp_irdy & cfg_proto_en;

    // Check which requesting ports still have QoS credits
    always_comb begin
        for (int i = 0; i < NUM_PROTOS; i++) begin
            has_credit[i] = (qos_credits[i] > 0) && (cfg_proto_weight[i] > 0);
        end
    end

    // Replenish credits when all currently requesting ports have exhausted their quota
    assign need_replenish = (|req_vec) && !(|(req_vec & has_credit));

    // Active requests eligible for arbitration
    assign active_req = need_replenish ? req_vec : (req_vec & has_credit);

    // -------------------------------------------------------------------------
    // 2-Beat Atomic Lock for 256B Latency-Optimized Flit (2 x 1024-bit = 2048b)
    // -------------------------------------------------------------------------
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            beat_phase   <= 1'b0;
            locked_grant <= '0;
        end else if (link_active && adp_tx_ready && adp_tx_valid) begin
            if (beat_phase == 1'b0) begin
                beat_phase   <= 1'b1;
                locked_grant <= grant_vec; // Lock protocol (or NOP) for Beat 1
            end else begin
                beat_phase   <= 1'b0;
                locked_grant <= '0;
            end
        end
    end

    // -------------------------------------------------------------------------
    // Weighted Round-Robin Arbiter (Evaluated only on Beat 0)
    // -------------------------------------------------------------------------
    logic [NUM_PROTOS-1:0] masked_req;
    logic [NUM_PROTOS-1:0] next_grant;

    assign masked_req = active_req & rr_mask;

    always_comb begin
        next_grant = '0;
        if (|masked_req) begin
            for (int i = 0; i < NUM_PROTOS; i++) begin
                if (masked_req[i]) begin
                    next_grant[i] = 1'b1;
                    break;
                end
            end
        end else if (|active_req) begin
            for (int i = 0; i < NUM_PROTOS; i++) begin
                if (active_req[i]) begin
                    next_grant[i] = 1'b1;
                    break;
                end
            end
        end
    end

    // Select Final Grant
    always_comb begin
        if (!link_active) begin
            grant_vec = '0;
        end else if (beat_phase == 1'b1) begin
            grant_vec = locked_grant;
        end else if (cfg_mpe_mode == MPE_DISABLED) begin
            grant_vec = { {(NUM_PROTOS-1){1'b0}}, req_vec };
        end else begin
            grant_vec = next_grant;
        end
    end

    // -------------------------------------------------------------------------
    // QoS Credit & Round-Robin Pointer Update (On Beat 1 Flit Completion)
    // -------------------------------------------------------------------------
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rr_mask <= '1;
            for (int i = 0; i < NUM_PROTOS; i++) begin
                qos_credits[i] <= '0;
            end
        end else if (link_active && adp_tx_ready && (beat_phase == 1'b1)) begin
            // Update Round-Robin mask when a valid protocol flit finishes
            if (|grant_vec) begin
                for (int i = 0; i < NUM_PROTOS; i++) begin
                    if (grant_vec[i]) begin
                        rr_mask <= ~((1 << (i + 1)) - 1);
                    end
                end
            end

            // Update DWRR Credits
            for (int i = 0; i < NUM_PROTOS; i++) begin
                if (need_replenish) begin
                    // Reload configured weight and deduct 1 if this port just won
                    if (grant_vec[i])
                        qos_credits[i] <= cfg_proto_weight[i] - 1'b1;
                    else
                        qos_credits[i] <= cfg_proto_weight[i];
                end else if (grant_vec[i] && (qos_credits[i] > 0)) begin
                    qos_credits[i] <= qos_credits[i] - 1'b1;
                end
            end
        end else if (!link_active) begin
            // Pre-load weights while link is training
            for (int i = 0; i < NUM_PROTOS; i++) begin
                qos_credits[i] <= cfg_proto_weight[i];
            end
        end
    end

    // -------------------------------------------------------------------------
    // 1024-bit Output MUX & Enhanced MPE 2-Beat NOP Injection
    // -------------------------------------------------------------------------
    always_comb begin
        fdi_pl_trdy          = '0;
        adp_tx_valid         = 1'b0;
        adp_tx_data          = '0;
        adp_tx_meta.proto_id = PROTO_NOP;
        adp_tx_meta.beat_idx = beat_phase;
        adp_tx_meta.is_nop   = 1'b0;

        if (link_active) begin
            if (|grant_vec) begin
                adp_tx_valid = 1'b1;
                for (int i = 0; i < NUM_PROTOS; i++) begin
                    if (grant_vec[i]) begin
                        fdi_pl_trdy[i]       = adp_tx_ready;
                        adp_tx_data          = fdi_lp_data[i];
                        adp_tx_meta.proto_id = cfg_port_proto_id[i];
                        adp_tx_meta.is_nop   = 1'b0;
                    end
                end
            end else if (cfg_mpe_mode == MPE_ENHANCED) begin
                // Inject 2-beat 256B NOP flit when no protocol stack is ready
                adp_tx_valid         = 1'b1;
                adp_tx_data          = '0;
                adp_tx_meta.proto_id = PROTO_NOP;
                adp_tx_meta.is_nop   = 1'b1;
            end
        end
    end

endmodule

