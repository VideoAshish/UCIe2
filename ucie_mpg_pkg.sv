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

    // Multi-Protocol Enable (MPE) Operating Modes negotiated via Sideband
    typedef enum logic [1:0] {
        MPE_DISABLED     = 2'b00, // Single protocol mode
        MPE_REGULAR      = 2'b01, // Fixed time-division / identical protocol sharing
        MPE_ENHANCED     = 2'b10  // Dynamic arbitration up to 100% BW with NOP interleaving
    } ucie_mpe_mode_e;

    // Flit Format Configuration
    typedef enum logic [1:0] {
        FLIT_68B         = 2'b00,
        FLIT_256B_STD    = 2'b01,
        FLIT_256B_LATOPT = 2'b10
    } ucie_flit_fmt_e;

endpackage

