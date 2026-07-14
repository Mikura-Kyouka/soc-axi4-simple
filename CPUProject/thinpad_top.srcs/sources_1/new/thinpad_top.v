`default_nettype none

// ============================================================================
// thinpad_top — LA32R CPU SoC for FPGA verification
//
// Architecture:
//   ┌──────────────┐
//   │   core_top   │  LA32R CPU (AXI4 master)
//   │   (CPU)      │
//   └──┬───────┬───┘
//      │ AXI4  │
//      ▼       ▼
//   ┌─────────────────────────────┐
//   │    AXI Interconnect         │
//   │    (address decoder + MUX)  │
//   └──┬────────┬─────────────────┘
//      │        │            │
//      ▼        ▼            ▼
//   ┌──────┐ ┌──────┐ ┌──────────┐
//   │Base  │ │Ext   │ │  UART    │
//   │SRAM  │ │SRAM  │ │  115200  │
//   │bridge│ │bridge│ │  bridge  │
//   └──────┘ └──────┘ └──────────┘
//
// Address map:
//   0x1c000000 ~ 0x1c3FFFFF → BaseRAM (4MB)
//   0x1c400000 ~ 0x1c7FFFFF → ExtRAM  (4MB)
//   0xBFD003F8              → UART Data (R/W)
//   0xBFD003FC              → UART Status (R)
//
// Required Xilinx IP:
//   - Clocking Wizard (clk_wiz_0): 50MHz in → cpu_clk out + locked
//     The output frequency should match the desired CPU clock.
//     All logic runs on this single clock domain.
//
// Tuning for different CPU frequencies:
//   - axi_sram_bridge: adjust SRAM_ACCESS_CYCLES so total access time
//     (SRAM_ACCESS_CYCLES / f_clk) exceeds the SRAM's access time.
//     E.g., 2 cycles at 50MHz = 40ns; 4 cycles at 200MHz = 20ns.
//   - axi_uart: set CLK_FREQ_HZ to match the PLL output frequency.
// ============================================================================

module thinpad_top #(
    parameter FAST_SIM = 0    // 1 = fast UART simulation (1 bit per clock)
) (
    // Clock and reset
    input  wire        clk_50M,           // 50MHz board clock
    input  wire        clk_11M0592,       // 11.0592MHz (unused, kept for compatibility)
    input  wire        clock_btn,         // BTN5 manual clock (unused)
    input  wire        reset_btn,         // BTN6 manual reset (active high)

    // BaseRAM (async SRAM, 1M x 32-bit = 4MB)
    inout  wire [31:0] base_ram_data,
    output wire [19:0] base_ram_addr,
    output wire [ 3:0] base_ram_be_n,
    output wire        base_ram_ce_n,
    output wire        base_ram_oe_n,
    output wire        base_ram_we_n,

    // ExtRAM (async SRAM, 1M x 32-bit = 4MB)
    inout  wire [31:0] ext_ram_data,
    output wire [19:0] ext_ram_addr,
    output wire [ 3:0] ext_ram_be_n,
    output wire        ext_ram_ce_n,
    output wire        ext_ram_oe_n,
    output wire        ext_ram_we_n,

    // Serial port
    output wire        txd,
    input  wire        rxd
);

    // ========================================================================
    // Parameters (adjust to match PLL configuration)
    // ========================================================================
    // CPU clock frequency in Hz — MUST match clk_wiz_0 PLL output
    // Current PLL: CLKFBOUT_MULT=18, CLKOUT0_DIVIDE=45 → 50MHz*18/45 = 20MHz
    localparam CPU_CLK_HZ     = 20_000_000;

    // SRAM access cycles per beat — adjust based on CPU frequency and SRAM speed
    // At 50MHz:      2 cycles = 40ns  (safe for most async SRAMs)
    // At 100MHz:     2 cycles = 20ns  (may need 3 for slower SRAMs)
    // At 150-200MHz: 3 cycles = 20ns/15ns (adjust as needed)
    localparam SRAM_ACCESS = 2;

    // ========================================================================
    // Clock and reset generation
    // ========================================================================
    wire cpu_clk;
    wire pll_locked;

    // Xilinx Clocking Wizard IP
    // User must configure this IP in Vivado:
    //   - Input:  clk_in1 = 50 MHz
    //   - Output: clk_out1 = desired CPU frequency
    //   - Enable "locked" output
    clk_wiz_0 u_pll (
        .clk_in1  (clk_50M),
        .clk_out1 (cpu_clk),
        .reset    (1'b0),           // PLL reset tied off; use board reset if desired
        .locked   (pll_locked)
    );

    // CPU active-low reset: assert when PLL not locked OR reset button pressed
    // Async assert, sync deassert to cpu_clk domain
    reg [1:0] rst_sync;
    wire      cpu_rst_n;

    always @(posedge cpu_clk or negedge pll_locked) begin
        if (!pll_locked) begin
            rst_sync <= 2'b00;
        end else begin
            rst_sync <= {rst_sync[0], ~reset_btn};
        end
    end
    assign cpu_rst_n = rst_sync[1];   // deassert only when pll_locked && !reset_btn for 2 cycles

    // ========================================================================
    // CPU signals (AXI4 master)
    // ========================================================================
    wire [ 3:0] cpu_arid;
    wire [31:0] cpu_araddr;
    wire [ 7:0] cpu_arlen;
    wire [ 2:0] cpu_arsize;
    wire [ 1:0] cpu_arburst;
    wire [ 1:0] cpu_arlock;
    wire [ 3:0] cpu_arcache;
    wire [ 2:0] cpu_arprot;
    wire        cpu_arvalid;
    wire        cpu_arready;

    wire [ 3:0] cpu_rid;
    wire [31:0] cpu_rdata;
    wire [ 1:0] cpu_rresp;
    wire        cpu_rlast;
    wire        cpu_rvalid;
    wire        cpu_rready;

    wire [ 3:0] cpu_awid;
    wire [31:0] cpu_awaddr;
    wire [ 7:0] cpu_awlen;
    wire [ 2:0] cpu_awsize;
    wire [ 1:0] cpu_awburst;
    wire [ 1:0] cpu_awlock;
    wire [ 3:0] cpu_awcache;
    wire [ 2:0] cpu_awprot;
    wire        cpu_awvalid;
    wire        cpu_awready;

    wire [ 3:0] cpu_wid;
    wire [31:0] cpu_wdata;
    wire [ 3:0] cpu_wstrb;
    wire        cpu_wlast;
    wire        cpu_wvalid;
    wire        cpu_wready;

    wire [ 3:0] cpu_bid;
    wire [ 1:0] cpu_bresp;
    wire        cpu_bvalid;
    wire        cpu_bready;

    // ========================================================================
    // CPU instantiation
    // ========================================================================
    core_top #(
        .TLBNUM(16)
    ) u_cpu (
        .aclk                 (cpu_clk),
        .aresetn              (cpu_rst_n),
        .intrpt               (8'h00),

        // AXI read request
        .arid                 (cpu_arid),
        .araddr               (cpu_araddr),
        .arlen                (cpu_arlen),
        .arsize               (cpu_arsize),
        .arburst              (cpu_arburst),
        .arlock               (cpu_arlock),
        .arcache              (cpu_arcache),
        .arprot               (cpu_arprot),
        .arvalid              (cpu_arvalid),
        .arready              (cpu_arready),

        // AXI read data
        .rid                  (cpu_rid),
        .rdata                (cpu_rdata),
        .rresp                (cpu_rresp),
        .rlast                (cpu_rlast),
        .rvalid               (cpu_rvalid),
        .rready               (cpu_rready),

        // AXI write request
        .awid                 (cpu_awid),
        .awaddr               (cpu_awaddr),
        .awlen                (cpu_awlen),
        .awsize               (cpu_awsize),
        .awburst              (cpu_awburst),
        .awlock               (cpu_awlock),
        .awcache              (cpu_awcache),
        .awprot               (cpu_awprot),
        .awvalid              (cpu_awvalid),
        .awready              (cpu_awready),

        // AXI write data
        .wid                  (cpu_wid),
        .wdata                (cpu_wdata),
        .wstrb                (cpu_wstrb),
        .wlast                (cpu_wlast),
        .wvalid               (cpu_wvalid),
        .wready               (cpu_wready),

        // AXI write response
        .bid                  (cpu_bid),
        .bresp                (cpu_bresp),
        .bvalid               (cpu_bvalid),
        .bready               (cpu_bready),

        // Debug
        .break_point          (1'b0),
        .infor_flag           (1'b0),
        .reg_num              (5'd0),
        .ws_valid             (),
        .rf_rdata             (),
        .debug0_wb_pc         (),
        .debug0_wb_rf_wen     (),
        .debug0_wb_rf_wnum    (),
        .debug0_wb_rf_wdata   ()
    );

    // ========================================================================
    // Address decoding
    // ========================================================================
    // Read address decode
    wire ar_sel_base, ar_sel_ext, ar_sel_uart, ar_sel_err;
    assign ar_sel_base = (cpu_araddr >= 32'h1c000000) && (cpu_araddr < 32'h1c400000);
    assign ar_sel_ext  = (cpu_araddr >= 32'h1c400000) && (cpu_araddr < 32'h1c800000);
    assign ar_sel_uart = (cpu_araddr == 32'hBFD003F8) || (cpu_araddr == 32'hBFD003FC);
    assign ar_sel_err  = !(ar_sel_base || ar_sel_ext || ar_sel_uart);

    // Write address decode
    wire aw_sel_base, aw_sel_ext, aw_sel_uart, aw_sel_err;
    assign aw_sel_base = (cpu_awaddr >= 32'h1c000000) && (cpu_awaddr < 32'h1c400000);
    assign aw_sel_ext  = (cpu_awaddr >= 32'h1c400000) && (cpu_awaddr < 32'h1c800000);
    assign aw_sel_uart = (cpu_awaddr == 32'hBFD003F8) || (cpu_awaddr == 32'hBFD003FC);
    assign aw_sel_err  = !(aw_sel_base || aw_sel_ext || aw_sel_uart);

    // ========================================================================
    // Slave AXI signals — BaseRAM bridge
    // ========================================================================
    wire        base_arvalid, base_arready, base_rvalid, base_rlast;
    wire [ 3:0] base_rid;
    wire [31:0] base_rdata;
    wire [ 1:0] base_rresp;
    wire        base_rready;
    wire        base_awvalid, base_awready;
    wire        base_wready;
    wire        base_bvalid, base_bready;
    wire [ 3:0] base_bid;
    wire [ 1:0] base_bresp;

    // ========================================================================
    // Slave AXI signals — ExtRAM bridge
    // ========================================================================
    wire        ext_arvalid, ext_arready, ext_rvalid, ext_rlast;
    wire [ 3:0] ext_rid;
    wire [31:0] ext_rdata;
    wire [ 1:0] ext_rresp;
    wire        ext_rready;
    wire        ext_awvalid, ext_awready;
    wire        ext_wready;
    wire        ext_bvalid, ext_bready;
    wire [ 3:0] ext_bid;
    wire [ 1:0] ext_bresp;

    // ========================================================================
    // Slave AXI signals — UART bridge
    // ========================================================================
    wire        uart_arvalid, uart_arready, uart_rvalid, uart_rlast;
    wire [ 3:0] uart_rid;
    wire [31:0] uart_rdata;
    wire [ 1:0] uart_rresp;
    wire        uart_rready;
    wire        uart_awvalid, uart_awready;
    wire        uart_wready;
    wire        uart_bvalid, uart_bready;
    wire [ 3:0] uart_bid;
    wire [ 1:0] uart_bresp;

    // ========================================================================
    // Slave AXI signals — Error slave (for unmapped addresses)
    // ========================================================================
    wire        err_arvalid, err_arready, err_rvalid, err_rlast;
    wire [ 3:0] err_rid;
    wire [31:0] err_rdata;
    wire [ 1:0] err_rresp;
    wire        err_rready;
    wire        err_awvalid, err_awready;
    wire        err_wready;
    wire        err_bvalid, err_bready;
    wire [ 3:0] err_bid;
    wire [ 1:0] err_bresp;

    // ========================================================================
    // AXI Interconnect — AR channel (CPU → slaves)
    // ========================================================================
    assign base_arvalid = cpu_arvalid && ar_sel_base;
    assign ext_arvalid  = cpu_arvalid && ar_sel_ext;
    assign uart_arvalid = cpu_arvalid && ar_sel_uart;
    assign err_arvalid  = cpu_arvalid && ar_sel_err;

    assign cpu_arready  = (ar_sel_base && base_arready) ||
                          (ar_sel_ext  && ext_arready)  ||
                          (ar_sel_uart && uart_arready) ||
                          (ar_sel_err  && err_arready);

    // ========================================================================
    // AXI Interconnect — R channel tracking (slave → CPU)
    // ========================================================================
    // Track which slave is handling the current read burst.
    // Note: assumes single outstanding read transaction.
    reg [1:0] r_slave;   // 0=base, 1=ext, 2=uart, 3=err
    always @(posedge cpu_clk or negedge cpu_rst_n) begin
        if (!cpu_rst_n) begin
            r_slave <= 2'd3;
        end else if (cpu_arvalid && cpu_arready) begin
            if      (ar_sel_base) r_slave <= 2'd0;
            else if (ar_sel_ext)  r_slave <= 2'd1;
            else if (ar_sel_uart) r_slave <= 2'd2;
            else                  r_slave <= 2'd3;
        end
    end

    // R channel MUX (slave → CPU)
    assign cpu_rid   = (r_slave == 2'd0) ? base_rid   :
                       (r_slave == 2'd1) ? ext_rid    :
                       (r_slave == 2'd2) ? uart_rid   : err_rid;
    assign cpu_rdata = (r_slave == 2'd0) ? base_rdata :
                       (r_slave == 2'd1) ? ext_rdata  :
                       (r_slave == 2'd2) ? uart_rdata : err_rdata;
    assign cpu_rresp = (r_slave == 2'd0) ? base_rresp :
                       (r_slave == 2'd1) ? ext_rresp  :
                       (r_slave == 2'd2) ? uart_rresp : err_rresp;
    assign cpu_rlast = (r_slave == 2'd0) ? base_rlast :
                       (r_slave == 2'd1) ? ext_rlast  :
                       (r_slave == 2'd2) ? uart_rlast : err_rlast;
    assign cpu_rvalid = (r_slave == 2'd0) ? base_rvalid :
                        (r_slave == 2'd1) ? ext_rvalid  :
                        (r_slave == 2'd2) ? uart_rvalid : err_rvalid;

    // R channel ready routing (CPU → slave)
    assign base_rready = (r_slave == 2'd0) && cpu_rready;
    assign ext_rready  = (r_slave == 2'd1) && cpu_rready;
    assign uart_rready = (r_slave == 2'd2) && cpu_rready;
    assign err_rready  = (r_slave == 2'd3) && cpu_rready;

    // ========================================================================
    // AXI Interconnect — AW channel (CPU → slaves)
    // ========================================================================
    assign base_awvalid = cpu_awvalid && aw_sel_base;
    assign ext_awvalid  = cpu_awvalid && aw_sel_ext;
    assign uart_awvalid = cpu_awvalid && aw_sel_uart;
    assign err_awvalid  = cpu_awvalid && aw_sel_err;

    assign cpu_awready  = (aw_sel_base && base_awready) ||
                          (aw_sel_ext  && ext_awready)  ||
                          (aw_sel_uart && uart_awready) ||
                          (aw_sel_err  && err_awready);

    // ========================================================================
    // AXI Interconnect — W channel (CPU → slaves)
    // ========================================================================
    // Track which slave for current write burst.
    // Reset tracking on B handshake to prevent stale w_slave values.
    reg [1:0] w_slave;
    always @(posedge cpu_clk or negedge cpu_rst_n) begin
        if (!cpu_rst_n) begin
            w_slave <= 2'd3;
        end else if (cpu_awvalid && cpu_awready) begin
            if      (aw_sel_base) w_slave <= 2'd0;
            else if (aw_sel_ext)  w_slave <= 2'd1;
            else if (aw_sel_uart) w_slave <= 2'd2;
            else                  w_slave <= 2'd3;
        end else if (cpu_bvalid && cpu_bready) begin
            w_slave <= 2'd3;   // write complete, clear tracking
        end
    end

    // W valid routing: combine registered w_slave (for beats after AW)
    // and combinational aw_sel (for W arriving same cycle as AW).
    wire w_to_base = (w_slave == 2'd0) || (cpu_awvalid && aw_sel_base);
    wire w_to_ext  = (w_slave == 2'd1) || (cpu_awvalid && aw_sel_ext);
    wire w_to_uart = (w_slave == 2'd2) || (cpu_awvalid && aw_sel_uart);
    wire w_to_err  = (w_slave == 2'd3) || (cpu_awvalid && aw_sel_err);

    // W channel ready MUX (slave → CPU)
    assign cpu_wready = (w_to_base && base_wready) ||
                        (w_to_ext  && ext_wready)  ||
                        (w_to_uart && uart_wready) ||
                        (w_to_err  && err_wready);

    // ========================================================================
    // AXI Interconnect — B channel (slaves → CPU)
    // ========================================================================
    assign cpu_bid   = (w_slave == 2'd0) ? base_bid   :
                       (w_slave == 2'd1) ? ext_bid    :
                       (w_slave == 2'd2) ? uart_bid   : err_bid;
    assign cpu_bresp = (w_slave == 2'd0) ? base_bresp :
                       (w_slave == 2'd1) ? ext_bresp  :
                       (w_slave == 2'd2) ? uart_bresp : err_bresp;
    assign cpu_bvalid = (w_slave == 2'd0) ? base_bvalid :
                        (w_slave == 2'd1) ? ext_bvalid  :
                        (w_slave == 2'd2) ? uart_bvalid : err_bvalid;

    // B channel ready routing (CPU → slave)
    assign base_bready = (w_slave == 2'd0) && cpu_bready;
    assign ext_bready  = (w_slave == 2'd1) && cpu_bready;
    assign uart_bready = (w_slave == 2'd2) && cpu_bready;
    assign err_bready  = (w_slave == 2'd3) && cpu_bready;

    // ========================================================================
    // BaseRAM SRAM bridge
    // ========================================================================
    axi_sram_bridge #(
        .SRAM_ACCESS_CYCLES(SRAM_ACCESS)
    ) u_base_sram (
        .clk        (cpu_clk),
        .rst_n      (cpu_rst_n),

        // AXI read address
        .s_arid     (cpu_arid),
        .s_araddr   (cpu_araddr),
        .s_arlen    (cpu_arlen),
        .s_arsize   (cpu_arsize),
        .s_arburst  (cpu_arburst),
        .s_arvalid  (base_arvalid),
        .s_arready  (base_arready),

        // AXI read data
        .s_rid      (base_rid),
        .s_rdata    (base_rdata),
        .s_rresp    (base_rresp),
        .s_rlast    (base_rlast),
        .s_rvalid   (base_rvalid),
        .s_rready   (base_rready),

        // AXI write address
        .s_awid     (cpu_awid),
        .s_awaddr   (cpu_awaddr),
        .s_awlen    (cpu_awlen),
        .s_awsize   (cpu_awsize),
        .s_awburst  (cpu_awburst),
        .s_awvalid  (base_awvalid),
        .s_awready  (base_awready),

        // AXI write data
        .s_wdata    (cpu_wdata),
        .s_wstrb    (cpu_wstrb),
        .s_wlast    (cpu_wlast),
        .s_wvalid   (w_to_base && cpu_wvalid),
        .s_wready   (base_wready),

        // AXI write response
        .s_bid      (base_bid),
        .s_bresp    (base_bresp),
        .s_bvalid   (base_bvalid),
        .s_bready   (base_bready),

        // SRAM
        .sram_data  (base_ram_data),
        .sram_addr  (base_ram_addr),
        .sram_be_n  (base_ram_be_n),
        .sram_ce_n  (base_ram_ce_n),
        .sram_oe_n  (base_ram_oe_n),
        .sram_we_n  (base_ram_we_n)
    );

    // ========================================================================
    // ExtRAM SRAM bridge
    // ========================================================================
    axi_sram_bridge #(
        .SRAM_ACCESS_CYCLES(SRAM_ACCESS)
    ) u_ext_sram (
        .clk        (cpu_clk),
        .rst_n      (cpu_rst_n),

        // AXI read address
        .s_arid     (cpu_arid),
        .s_araddr   (cpu_araddr),
        .s_arlen    (cpu_arlen),
        .s_arsize   (cpu_arsize),
        .s_arburst  (cpu_arburst),
        .s_arvalid  (ext_arvalid),
        .s_arready  (ext_arready),

        // AXI read data
        .s_rid      (ext_rid),
        .s_rdata    (ext_rdata),
        .s_rresp    (ext_rresp),
        .s_rlast    (ext_rlast),
        .s_rvalid   (ext_rvalid),
        .s_rready   (ext_rready),

        // AXI write address
        .s_awid     (cpu_awid),
        .s_awaddr   (cpu_awaddr),
        .s_awlen    (cpu_awlen),
        .s_awsize   (cpu_awsize),
        .s_awburst  (cpu_awburst),
        .s_awvalid  (ext_awvalid),
        .s_awready  (ext_awready),

        // AXI write data
        .s_wdata    (cpu_wdata),
        .s_wstrb    (cpu_wstrb),
        .s_wlast    (cpu_wlast),
        .s_wvalid   (w_to_ext && cpu_wvalid),
        .s_wready   (ext_wready),

        // AXI write response
        .s_bid      (ext_bid),
        .s_bresp    (ext_bresp),
        .s_bvalid   (ext_bvalid),
        .s_bready   (ext_bready),

        // SRAM
        .sram_data  (ext_ram_data),
        .sram_addr  (ext_ram_addr),
        .sram_be_n  (ext_ram_be_n),
        .sram_ce_n  (ext_ram_ce_n),
        .sram_oe_n  (ext_ram_oe_n),
        .sram_we_n  (ext_ram_we_n)
    );

    // ========================================================================
    // UART bridge
    // ========================================================================
    axi_uart #(
        .CLK_FREQ_HZ(CPU_CLK_HZ),
        .FAST_SIM(FAST_SIM)
    ) u_uart (
        .clk        (cpu_clk),
        .rst_n      (cpu_rst_n),

        // AXI read address
        .s_arid     (cpu_arid),
        .s_araddr   (cpu_araddr),
        .s_arlen    (cpu_arlen),
        .s_arsize   (cpu_arsize),
        .s_arburst  (cpu_arburst),
        .s_arvalid  (uart_arvalid),
        .s_arready  (uart_arready),

        // AXI read data
        .s_rid      (uart_rid),
        .s_rdata    (uart_rdata),
        .s_rresp    (uart_rresp),
        .s_rlast    (uart_rlast),
        .s_rvalid   (uart_rvalid),
        .s_rready   (uart_rready),

        // AXI write address
        .s_awid     (cpu_awid),
        .s_awaddr   (cpu_awaddr),
        .s_awlen    (cpu_awlen),
        .s_awsize   (cpu_awsize),
        .s_awburst  (cpu_awburst),
        .s_awvalid  (uart_awvalid),
        .s_awready  (uart_awready),

        // AXI write data
        .s_wdata    (cpu_wdata),
        .s_wstrb    (cpu_wstrb),
        .s_wlast    (cpu_wlast),
        .s_wvalid   (w_to_uart && cpu_wvalid),
        .s_wready   (uart_wready),

        // AXI write response
        .s_bid      (uart_bid),
        .s_bresp    (uart_bresp),
        .s_bvalid   (uart_bvalid),
        .s_bready   (uart_bready),

        // Serial
        .txd        (txd),
        .rxd        (rxd)
    );

    // ========================================================================
    // Error slave — returns SLVERR for unmapped addresses
    // Handles both single-beat and burst accesses (silently discards data).
    // ========================================================================
    // Read error path
    reg         err_r_pending;
    reg  [ 3:0] err_rid_r;
    always @(posedge cpu_clk or negedge cpu_rst_n) begin
        if (!cpu_rst_n) begin
            err_r_pending <= 1'b0;
            err_rid_r     <= 4'd0;
        end else begin
            if (err_arvalid && err_arready) begin
                err_r_pending <= 1'b1;
                err_rid_r     <= cpu_arid;
            end else if (err_r_pending && cpu_rready) begin
                err_r_pending <= 1'b0;
            end
        end
    end
    assign err_arready = 1'b1;
    assign err_rvalid  = err_r_pending;
    assign err_rid     = err_rid_r;
    assign err_rdata   = 32'hDEAD_BEEF;
    assign err_rresp   = 2'b10;              // SLVERR
    assign err_rlast   = 1'b1;

    // Write error path: accept AW, accept all W beats, assert B on last
    reg         err_w_active;
    reg  [ 3:0] err_awid_r;
    always @(posedge cpu_clk or negedge cpu_rst_n) begin
        if (!cpu_rst_n) begin
            err_w_active <= 1'b0;
            err_awid_r   <= 4'd0;
        end else begin
            if (err_awvalid && err_awready) begin
                err_w_active <= 1'b1;
                err_awid_r   <= cpu_awid;
            end
            // Deactivate on last W beat accepted
            if (err_w_active && cpu_wvalid && err_wready && cpu_wlast) begin
                err_w_active <= 1'b0;
            end
        end
    end
    assign err_awready = !err_w_active;      // one write at a time
    assign err_wready  = 1'b1;
    assign err_bvalid  = err_w_active && cpu_wvalid && err_wready && cpu_wlast;
    assign err_bid     = err_awid_r;
    assign err_bresp   = 2'b10;              // SLVERR

    // ========================================================================
    // Unused signals
    // ========================================================================
    // clock_btn and clk_11M0592 are intentionally unused

endmodule

`default_nettype wire
