`default_nettype none

// ============================================================================
// axi_uart - AXI4 Slave to UART Bridge (115200-8-N-1)
//
// Register map:
//   addr[2]=0 (0xBFD003F8): Data register
//     Write [7:0] — transmit byte
//     Read  [7:0] — received byte (clears RX flag on read)
//   addr[2]=1 (0xBFD003FC): Status register (read-only)
//     [0] — TX idle (1 = can transmit)
//     [1] — RX data ready (1 = byte available)
// ============================================================================

module axi_uart #(
    parameter CLK_FREQ_HZ = 50_000_000,
    parameter FAST_SIM     = 0            // 1 = fast UART sim (1 bit per clock)
) (
    input  wire        clk,
    input  wire        rst_n,

    // AXI4 Slave
    input  wire [ 3:0] s_arid,
    input  wire [31:0] s_araddr,
    input  wire [ 7:0] s_arlen,
    input  wire [ 2:0] s_arsize,
    input  wire [ 1:0] s_arburst,
    input  wire        s_arvalid,
    output wire        s_arready,

    output wire [ 3:0] s_rid,
    output wire [31:0] s_rdata,
    output wire [ 1:0] s_rresp,
    output wire        s_rlast,
    output wire        s_rvalid,
    input  wire        s_rready,

    input  wire [ 3:0] s_awid,
    input  wire [31:0] s_awaddr,
    input  wire [ 7:0] s_awlen,
    input  wire [ 2:0] s_awsize,
    input  wire [ 1:0] s_awburst,
    input  wire        s_awvalid,
    output wire        s_awready,

    input  wire [31:0] s_wdata,
    input  wire [ 3:0] s_wstrb,
    input  wire        s_wlast,
    input  wire        s_wvalid,
    output wire        s_wready,

    output wire [ 3:0] s_bid,
    output wire [ 1:0] s_bresp,
    output wire        s_bvalid,
    input  wire        s_bready,

    // Serial lines
    output wire        txd,
    input  wire        rxd
);

    // ========================================================================
    // UART core signals
    // ========================================================================
    wire        tx_busy;
    reg         tx_start;
    reg  [ 7:0] tx_data_r;

    wire        rx_ready;       // from async_receiver: 1-cycle pulse
    wire [ 7:0] rx_data;

    // ========================================================================
    // RX capture (rx_ready is a 1-cycle pulse from async_receiver)
    // ========================================================================
    reg         rx_avail;
    reg  [ 7:0] rx_byte;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rx_avail <= 1'b0;
            rx_byte  <= 8'd0;
        end else begin
            // rx_ready is a 1-cycle pulse (auto-cleared via RxD_clear = rx_ready)
            if (rx_ready && !rx_avail) begin
                rx_avail <= 1'b1;
                rx_byte  <= rx_data;
            end else if (rx_ready && rx_avail) begin
                // Overrun: new byte arrived before CPU read the old one.
                // Overwrite old data (newest byte wins).
                rx_byte <= rx_data;
            end
            // Clear RX flag when CPU reads the data register
            if (s_arvalid && s_arready && (s_araddr[2] == 1'b0)) begin
                rx_avail <= 1'b0;
            end
        end
    end

    // ========================================================================
    // Write path — registers for tracking
    // ========================================================================
    reg [ 3:0] w_awid;
    reg [ 7:0] w_awlen;
    reg        w_aw_valid;     // AW has been accepted, waiting for W
    reg [ 7:0] w_beat;         // current write beat index
    reg        w_b_pending;    // B response is pending
    reg        w_data_reg;     // this transaction targets the data register

    // AW handshake — accept when no write in progress
    wire aw_fire;
    assign aw_fire   = s_awvalid && s_awready;
    assign s_awready = !w_aw_valid && !w_b_pending;

    // W handshake — accept when AW is valid or we're in a write burst
    // For data register writes: only accept if TX is not busy
    wire w_fire;
    wire tx_ready;
    assign tx_ready  = !tx_busy;
    assign s_wready  = (w_aw_valid || s_awvalid) &&           // have address context
                       (w_data_reg ? tx_ready : 1'b1);        // stall if TX busy (for data reg)
    assign w_fire    = s_wvalid && s_wready;

    // Effective address: use captured if AW already latched, else use incoming
    wire [31:0] eff_waddr;
    assign eff_waddr = w_aw_valid ? 32'd0 /* unused, same target */ : s_awaddr;

    // B channel
    assign s_bid    = w_awid;
    assign s_bresp  = 2'b00;
    assign s_bvalid = w_b_pending;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            w_awid      <= 4'd0;
            w_awlen     <= 8'd0;
            w_aw_valid  <= 1'b0;
            w_beat      <= 8'd0;
            w_b_pending <= 1'b0;
            w_data_reg  <= 1'b0;
            tx_start    <= 1'b0;
            tx_data_r   <= 8'd0;
        end else begin
            tx_start <= 1'b0;   // default: no TX start

            // Accept AW
            if (aw_fire) begin
                w_awid     <= s_awid;
                w_awlen    <= s_awlen;
                w_aw_valid <= 1'b1;
                w_beat     <= 8'd0;
                w_data_reg <= (s_awaddr[2] == 1'b0);  // is this a data register access?
            end

            // Accept W
            if (w_fire) begin
                // If targeting data register, start TX
                if ((w_aw_valid && w_data_reg) || (aw_fire && s_awaddr[2] == 1'b0)) begin
                    tx_start  <= 1'b1;
                    tx_data_r <= s_wdata[7:0];
                end

                // Check if this is the last beat
                if (s_wlast || w_beat == w_awlen) begin
                    w_aw_valid  <= 1'b0;
                    w_b_pending <= 1'b1;
                end else begin
                    w_beat <= w_beat + 8'd1;
                end
            end

            // B handshake
            if (s_bvalid && s_bready) begin
                w_b_pending <= 1'b0;
            end
        end
    end

    // ========================================================================
    // Read path — registers for tracking
    // ========================================================================
    reg [ 3:0] r_arid;
    reg [ 7:0] r_arlen;
    reg        r_active;
    reg [ 7:0] r_beat;

    wire ar_fire;
    assign ar_fire   = s_arvalid && s_arready;
    assign s_arready = !r_active;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            r_arid   <= 4'd0;
            r_arlen  <= 8'd0;
            r_active <= 1'b0;
            r_beat   <= 8'd0;
        end else begin
            if (ar_fire) begin
                r_arid   <= s_arid;
                r_arlen  <= s_arlen;
                r_active <= 1'b1;
                r_beat   <= 8'd0;
            end else if (r_active && s_rvalid && s_rready) begin
                if (r_beat == r_arlen) begin
                    r_active <= 1'b0;
                end else begin
                    r_beat <= r_beat + 8'd1;
                end
            end
        end
    end

    assign s_rid    = r_arid;
    assign s_rlast  = (r_beat == r_arlen);
    assign s_rvalid = r_active;

    // Read data: decode address from the original AR
    // (araddr is only valid during AR handshake; for bursts, we latch it)
    reg [31:0] r_araddr_latched;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            r_araddr_latched <= 32'd0;
        end else if (ar_fire) begin
            r_araddr_latched <= s_araddr;
        end
    end

    wire r_sel_data = (r_araddr_latched[2] == 1'b0);
    wire r_sel_stat = (r_araddr_latched[2] == 1'b1);

    // Status word
    wire [31:0] status_word;
    assign status_word = {30'd0, rx_avail, ~tx_busy};

    assign s_rdata = r_sel_data ? {24'd0, rx_byte} :
                     r_sel_stat ? status_word : 32'd0;
    assign s_rresp = 2'b00;

    // ========================================================================
    // UART core instances
    // ========================================================================
    async_transmitter #(
        .ClkFrequency(CLK_FREQ_HZ),
        .Baud(115200),
        .FAST_SIM(FAST_SIM)
    ) u_tx (
        .clk       (clk),
        .TxD_start (tx_start),
        .TxD_data  (tx_data_r),
        .TxD       (txd),
        .TxD_busy  (tx_busy)
    );

    async_receiver #(
        .ClkFrequency(CLK_FREQ_HZ),
        .Baud(115200),
        .FAST_SIM(FAST_SIM)
    ) u_rx (
        .clk            (clk),
        .RxD            (rxd),
        .RxD_data_ready (rx_ready),
        .RxD_clear      (rx_ready),  // auto-clear: makes rx_ready a 1-cycle pulse
        .RxD_data       (rx_data)
    );

endmodule

`default_nettype wire
