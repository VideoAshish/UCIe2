module ucie_d2d_mpg_rx_demux
    import ucie_mpe_pkg::*;
#(
    parameter int NUM_PROTOS = 4,
    parameter int FLIT_WIDTH = 256
)(
    input  logic                                   clk,
    input  logic                                   rst_n,

    // Sideband Negotiated Configuration
    input  logic [NUM_PROTOS-1:0]                  cfg_proto_en,
    input  ucie_proto_id_e                         cfg_port_proto_id [NUM_PROTOS],

    // From D2D Adapter RX CRC/Retry Check Block
    input  logic                                   adp_rx_valid,
    input  logic [FLIT_WIDTH-1:0]                  adp_rx_data,
    input  ucie_proto_id_e                         adp_rx_proto_id,
    input  logic                                   adp_rx_sop,
    input  logic                                   adp_rx_eop,

    // Upstream Protocol Layer FDI RX Interfaces (To Protocol Stacks)
    output logic [NUM_PROTOS-1:0]                  fdi_pl_valid,
    output logic [NUM_PROTOS-1:0][FLIT_WIDTH-1:0]  fdi_pl_data,
    output logic [NUM_PROTOS-1:0]                  fdi_pl_sop,
    output logic [NUM_PROTOS-1:0]                  fdi_pl_eop,

    // Error Flag for Unmapped/Disabled Protocol IDs
    output logic                                   err_unmapped_proto
);

    logic [NUM_PROTOS-1:0] port_match;

    always_comb begin
        port_match         = '0;
        err_unmapped_proto = 1'b0;

        if (adp_rx_valid && (adp_rx_proto_id != PROTO_NOP)) begin
            for (int i = 0; i < NUM_PROTOS; i++) begin
                if (cfg_proto_en[i] && (cfg_port_proto_id[i] == adp_rx_proto_id)) begin
                    port_match[i] = 1'b1;
                end
            end

            // Flag error if a non-NOP flit arrives for an unconfigured protocol
            if (!(|port_match)) begin
                err_unmapped_proto = 1'b1;
            end
        end
    end

    // Registered Output Stage to meet timing on high-speed UCIe 3.0 (48/64 GT/s) clock domains
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            fdi_pl_valid <= '0;
            fdi_pl_data  <= '0;
            fdi_pl_sop   <= '0;
            fdi_pl_eop   <= '0;
        end else begin
            for (int i = 0; i < NUM_PROTOS; i++) begin
                fdi_pl_valid[i] <= adp_rx_valid && port_match[i];
                fdi_pl_data[i]  <= adp_rx_data;
                fdi_pl_sop[i]   <= adp_rx_sop;
                fdi_pl_eop[i]   <= adp_rx_eop;
            end
        end
    end

endmodule

