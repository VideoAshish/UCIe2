package ucie_mpg_pkg;

    // UCIe Standard Protocol IDs (4-bit encoding in FDI/Adapter Header)
    typedef enum logic [3:0] {
        PROTO_NOP        = 4'h0,
        PROTO_PCIE       = 4'h1,
        PROTO_CXL_IO     = 4'h2,
        PROTO_CXL_CACHE  = 4'h3,
        PROTO_CXL_MEM    = 4'h4,
        PROTO_STREAMING  = 4'h5,
        PROTO_MGMT       = 4'h6,
        PROTO_RSVD       = 4'hF
    } ucie_proto_id_e;

    // Multi-Protocol Enable (MPE) Operating Modes
    typedef enum logic [1:0] {
        MPE_DISABLED     = 2'b00,
        MPE_REGULAR      = 2'b01,
        MPE_ENHANCED     = 2'b10
    } ucie_mpe_mode_e;

    // 256B Latency-Optimized Flit Metadata (Passed alongside 1024-bit data beats)
    typedef struct packed {
        ucie_proto_id_e proto_id;
        logic           beat_idx;     // 0: Lower 128B (Half-Flit 0), 1: Upper 128B (Half-Flit 1)
        logic           is_nop;       // Asserted when Enhanced MPE injects idle/NOP flit
    } ucie_latopt_meta_t;

endpackage

