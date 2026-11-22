module ucie_d2d_mpg_rx_demux
    import ucie_mpg_pkg::*;
#(
    parameter int NUM_PROTOS = 4,
    parameter int DATA_WIDTH = 1024
)(
    input  logic                                   clk,
    input  logic                                   rst_n,

    // Sideband Negotiated Configuration
    input  logic [NUM_PROTOS-1:0]                  cfg_proto_en,
    input  ucie_proto_id_e                         cfg_port_proto_id [NUM_PROTOS],

    // From D2D Adapter 256B Latency-Optimized RX CRC/Retry Block
    input  logic                                   adp_rx_valid,
    input  logic [DATA_WIDTH-1:0]                  adp_rx_data,
    input  ucie_latopt_meta_t                      adp_rx_meta,

    // Upstream Protocol Layer FDI RX Interfaces (1024-bit per beat)
    output logic [NUM_PROTOS-1:0]                  fdi_pl_valid,
    output logic [NUM_PROTOS-1:0][DATA_WIDTH-1:0]  fdi_pl_data,
    output logic [NUM_PROTOS-1:0]                  fdi_pl_beat_idx,

    // Error Flags
    output logic                                   err_unmapped_proto,
    output logic                                   err_beat_seq
);

    logic [NUM_PROTOS-1:0] port_match;
    logic                  expected_beat;

    // Verify strict Beat 0 -> Beat 1 sequence for 256B Latency-Optimized flits
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            expected_beat <= 1'b0;
        end else if (adp_rx_valid) begin
            expected_beat <= ~expected_beat;
        end
    end

    assign err_beat_seq = adp_rx_valid && (adp_rx_meta.beat_idx != expected_beat);

    always_comb begin
        port_match         = '0;
        err_unmapped_proto = 1'b0;

        if (adp_rx_valid && !adp_rx_meta.is_nop && (adp_rx_meta.proto_id != PROTO_NOP)) begin
            for (int i = 0; i < NUM_PROTOS; i++) begin
                if (cfg_proto_en[i] && (cfg_port_proto_id[i] == adp_rx_meta.proto_id)) begin
                    port_match[i] = 1'b1;
                end
            end

            if (!(|port_match)) begin
                err_unmapped_proto = 1'b1;
            end
        end
    end

    // Registered 1024-bit Output Stage for Timing Closure
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            fdi_pl_valid    <= '0;
            fdi_pl_data     <= '0;
            fdi_pl_beat_idx <= '0;
        end else begin
            for (int i = 0; i < NUM_PROTOS; i++) begin
                fdi_pl_valid[i]    <= adp_rx_valid && port_match[i];
                fdi_pl_data[i]     <= adp_rx_data;
                fdi_pl_beat_idx[i] <= adp_rx_meta.beat_idx;
            end
        end
    end

endmodule

