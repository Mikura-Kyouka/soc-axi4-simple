`default_nettype none

// ============================================================================
// axi_sram_bridge - AXI4 to Asynchronous SRAM Bridge
//
// Converts AXI4 read/write transactions to async SRAM interface.
// Supports INCR bursts. SRAM access time = SRAM_ACCESS_CYCLES clocks per beat.
//
// Parameters:
//   SRAM_ACCESS_CYCLES : total clock cycles per SRAM beat.
//                        2 = 2-cycle access (setup + capture in consecutive cycles)
//                        At 50MHz:  2 cycles = 40ns
//                        At 100MHz: 2 cycles = 20ns, 3 cycles = 30ns
//                        At 200MHz: 3 cycles = 15ns, 4 cycles = 20ns
// ============================================================================

module axi_sram_bridge #(
    parameter SRAM_ACCESS_CYCLES = 2   // total cycles per SRAM access beat
) (
    input  wire        clk,
    input  wire        rst_n,

    // AXI4 Read Address
    input  wire [ 3:0] s_arid,
    input  wire [31:0] s_araddr,
    input  wire [ 7:0] s_arlen,
    input  wire [ 2:0] s_arsize,
    input  wire [ 1:0] s_arburst,
    input  wire        s_arvalid,
    output wire        s_arready,

    // AXI4 Read Data
    output wire [ 3:0] s_rid,
    output wire [31:0] s_rdata,
    output wire [ 1:0] s_rresp,
    output wire        s_rlast,
    output wire        s_rvalid,
    input  wire        s_rready,

    // AXI4 Write Address
    input  wire [ 3:0] s_awid,
    input  wire [31:0] s_awaddr,
    input  wire [ 7:0] s_awlen,
    input  wire [ 2:0] s_awsize,
    input  wire [ 1:0] s_awburst,
    input  wire        s_awvalid,
    output wire        s_awready,

    // AXI4 Write Data
    input  wire [31:0] s_wdata,
    input  wire [ 3:0] s_wstrb,
    input  wire        s_wlast,
    input  wire        s_wvalid,
    output wire        s_wready,

    // AXI4 Write Response
    output wire [ 3:0] s_bid,
    output wire [ 1:0] s_bresp,
    output wire        s_bvalid,
    input  wire        s_bready,

    // SRAM Interface
    inout  wire [31:0] sram_data,
    output wire [19:0] sram_addr,
    output wire [ 3:0] sram_be_n,
    output wire        sram_ce_n,
    output wire        sram_oe_n,
    output wire        sram_we_n
);

    // ========================================================================
    // State definitions
    // ========================================================================
    localparam S_IDLE      = 3'd0;
    localparam S_RACCESS   = 3'd1;   // read access: counter runs 0..SRAM_ACCESS_CYCLES-1
    localparam S_WACCESS   = 3'd2;   // write access: counter runs 0..SRAM_ACCESS_CYCLES-1
    localparam S_WWAIT     = 3'd3;   // wait for W channel data between write beats

    reg [2:0] state, next_state;

    // ========================================================================
    // Registered transaction context
    // ========================================================================
    reg [ 3:0] arid;
    reg [ 7:0] arlen;
    reg [ 2:0] arsize;
    reg [ 3:0] awid;
    reg [ 7:0] awlen;
    reg [ 2:0] awsize;
    reg [ 7:0] beat;          // current beat index (0..arlen/awlen)
    reg [31:0] addr;          // current byte address
    reg [ 7:0] cyc_cnt;       // cycle counter within a beat (0..SRAM_ACCESS_CYCLES-1)

    // ========================================================================
    // SRAM control registers
    // ========================================================================
    reg [19:0] sram_addr_r;
    reg        sram_ce_n_r;
    reg        sram_oe_n_r;
    reg        sram_we_n_r;
    reg [31:0] sram_wdata_r;
    reg [ 3:0] sram_be_n_r;

    // Captured read data
    reg [31:0] rdata_cap;

    // ========================================================================
    // Address increment per beat = 2^size bytes
    // Next-address computation
    // ========================================================================
    wire [31:0] r_beat_bytes;
    wire [31:0] w_beat_bytes;
    wire [31:0] r_next_addr;
    wire [31:0] w_next_addr;
    assign r_beat_bytes = (32'd1 << arsize);
    assign w_beat_bytes = (32'd1 << awsize);
    assign r_next_addr  = addr + r_beat_bytes;
    assign w_next_addr  = addr + w_beat_bytes;

    // ========================================================================
    // SRAM output assignments
    // ========================================================================
    assign sram_data = ((state == S_WACCESS) && (cyc_cnt < SRAM_ACCESS_CYCLES))
                        ? sram_wdata_r : 32'bz;
    assign sram_addr = sram_addr_r;
    assign sram_ce_n = sram_ce_n_r;
    assign sram_oe_n = sram_oe_n_r;
    assign sram_we_n = sram_we_n_r;
    assign sram_be_n = sram_be_n_r;

    // ========================================================================
    // AXI output assignments
    // ========================================================================
    assign s_arready = (state == S_IDLE);
    assign s_awready = (state == S_IDLE);

    assign s_rid    = arid;
    assign s_rdata  = rdata_cap;
    assign s_rresp  = 2'b00;
    assign s_rlast  = (beat == arlen);
    assign s_rvalid = (state == S_RACCESS) && (cyc_cnt == SRAM_ACCESS_CYCLES - 1);

    assign s_wready = ((state == S_IDLE) && s_awvalid) ||    // first beat, data may arrive with AW
                      (state == S_WWAIT) ||                   // waiting for next beat data
                      ((state == S_WACCESS) &&                // in write cycle, accept early next beat
                       (cyc_cnt == SRAM_ACCESS_CYCLES - 1) &&
                       (beat < awlen));

    assign s_bid    = awid;
    assign s_bresp  = 2'b00;
    assign s_bvalid = (state == S_WACCESS) && (cyc_cnt == SRAM_ACCESS_CYCLES - 1);

    // ========================================================================
    // State machine: sequential logic
    // ========================================================================
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state    <= S_IDLE;
            arid     <= 4'd0;
            arlen    <= 8'd0;
            arsize   <= 3'd0;
            awid     <= 4'd0;
            awlen    <= 8'd0;
            awsize   <= 3'd0;
            beat     <= 8'd0;
            addr     <= 32'd0;
            cyc_cnt  <= 8'd0;
            sram_addr_r  <= 20'd0;
            sram_ce_n_r  <= 1'b1;
            sram_oe_n_r  <= 1'b1;
            sram_we_n_r  <= 1'b1;
            sram_wdata_r <= 32'd0;
            sram_be_n_r  <= 4'hF;
            rdata_cap    <= 32'd0;
        end else begin
            state <= next_state;

            case (state)

                S_IDLE: begin
                    cyc_cnt <= 8'd0;
                    beat    <= 8'd0;
                    if (s_arvalid && s_arready) begin
                        // Accept read burst
                        arid   <= s_arid;
                        arlen  <= s_arlen;
                        arsize <= s_arsize;
                        addr   <= s_araddr;
                        // Start SRAM read cycle
                        sram_addr_r <= s_araddr[21:2];
                        sram_ce_n_r <= 1'b0;
                        sram_oe_n_r <= 1'b0;
                        sram_we_n_r <= 1'b1;
                        sram_be_n_r <= 4'h0;   // read all bytes
                    end else if (s_awvalid && s_awready) begin
                        // Accept write burst
                        awid   <= s_awid;
                        awlen  <= s_awlen;
                        awsize <= s_awsize;
                        addr   <= s_awaddr;
                        if (s_wvalid) begin
                            // W data ready, start write immediately
                            sram_addr_r  <= s_awaddr[21:2];
                            sram_ce_n_r  <= 1'b0;
                            sram_oe_n_r  <= 1'b1;
                            sram_we_n_r  <= 1'b0;
                            sram_wdata_r <= s_wdata;
                            sram_be_n_r  <= ~s_wstrb;
                        end else begin
                            // Need to wait for W data
                            sram_ce_n_r <= 1'b1;
                            sram_we_n_r <= 1'b1;
                        end
                    end
                end

                S_RACCESS: begin
                    if (cyc_cnt < SRAM_ACCESS_CYCLES - 1) begin
                        cyc_cnt <= cyc_cnt + 8'd1;
                    end
                    // Capture data at the last cycle
                    if (cyc_cnt == SRAM_ACCESS_CYCLES - 2) begin
                        rdata_cap <= sram_data;
                    end
                    // Handshake and advance or finish
                    if (cyc_cnt == SRAM_ACCESS_CYCLES - 1) begin
                        if (s_rready) begin  // rvalid is 1 at this point
                            if (beat < arlen) begin
                                // Next beat
                                beat <= beat + 8'd1;
                                addr <= r_next_addr;
                                cyc_cnt <= 8'd0;
                                sram_addr_r <= r_next_addr[21:2];
                                sram_ce_n_r <= 1'b0;
                                sram_oe_n_r <= 1'b0;
                            end else begin
                                // Last beat done
                                sram_ce_n_r <= 1'b1;
                                sram_oe_n_r <= 1'b1;
                            end
                        end
                    end
                end

                S_WWAIT: begin
                    if (s_wvalid) begin
                        sram_addr_r  <= addr[21:2];
                        sram_ce_n_r  <= 1'b0;
                        sram_oe_n_r  <= 1'b1;
                        sram_we_n_r  <= 1'b0;
                        sram_wdata_r <= s_wdata;
                        sram_be_n_r  <= ~s_wstrb;
                    end
                end

                S_WACCESS: begin
                    if (cyc_cnt < SRAM_ACCESS_CYCLES - 1) begin
                        cyc_cnt <= cyc_cnt + 8'd1;
                    end
                    if (cyc_cnt == SRAM_ACCESS_CYCLES - 1) begin
                        if (s_bready) begin  // bvalid is 1 at this point
                            if (beat < awlen) begin
                                // Next beat
                                beat <= beat + 8'd1;
                                addr <= w_next_addr;
                                cyc_cnt <= 8'd0;
                                if (s_wvalid) begin
                                    // W data ready for next beat
                                    sram_addr_r  <= w_next_addr[21:2];
                                    sram_ce_n_r  <= 1'b0;
                                    sram_oe_n_r  <= 1'b1;
                                    sram_we_n_r  <= 1'b0;
                                    sram_wdata_r <= s_wdata;
                                    sram_be_n_r  <= ~s_wstrb;
                                end else begin
                                    sram_ce_n_r <= 1'b1;
                                    sram_we_n_r <= 1'b1;
                                end
                            end else begin
                                // Last beat done
                                sram_ce_n_r <= 1'b1;
                                sram_we_n_r <= 1'b1;
                            end
                        end
                    end
                end

                default: begin
                    sram_ce_n_r <= 1'b1;
                    sram_oe_n_r <= 1'b1;
                    sram_we_n_r <= 1'b1;
                end
            endcase
        end
    end

    // ========================================================================
    // State machine: next-state logic
    // ========================================================================
    always @(*) begin
        next_state = state;
        case (state)
            S_IDLE: begin
                if (s_arvalid)
                    next_state = S_RACCESS;
                else if (s_awvalid) begin
                    if (s_wvalid)
                        next_state = S_WACCESS;
                    else
                        next_state = S_WWAIT;
                end
            end

            S_RACCESS: begin
                if (cyc_cnt == SRAM_ACCESS_CYCLES - 1) begin
                    if (s_rready) begin
                        if (beat < arlen)
                            next_state = S_RACCESS;   // stay, next beat
                        else
                            next_state = S_IDLE;
                    end
                    // else: stall in S_RACCESS until rready
                end
            end

            S_WWAIT: begin
                if (s_wvalid)
                    next_state = S_WACCESS;
            end

            S_WACCESS: begin
                if (cyc_cnt == SRAM_ACCESS_CYCLES - 1) begin
                    if (s_bready) begin
                        if (beat < awlen) begin
                            if (s_wvalid)
                                next_state = S_WACCESS;   // W data ready, continue
                            else
                                next_state = S_WWAIT;     // wait for W data
                        end else
                            next_state = S_IDLE;
                    end
                    // else: stall in S_WACCESS until bready
                end
            end

            default: next_state = S_IDLE;
        endcase
    end

endmodule

`default_nettype wire
