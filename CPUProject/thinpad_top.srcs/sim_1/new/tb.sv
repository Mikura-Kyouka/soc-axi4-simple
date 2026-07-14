`timescale 1ns / 1ps

module tb;

    reg clk_50M;
    reg clk_11M0592;
    reg reset_btn;
    reg clock_btn;

    wire txd;
    wire rxd;

    wire [31:0] base_ram_data;
    wire [19:0] base_ram_addr;
    wire [ 3:0] base_ram_be_n;
    wire        base_ram_ce_n;
    wire        base_ram_oe_n;
    wire        base_ram_we_n;

    wire [31:0] ext_ram_data;
    wire [19:0] ext_ram_addr;
    wire [ 3:0] ext_ram_be_n;
    wire        ext_ram_ce_n;
    wire        ext_ram_oe_n;
    wire        ext_ram_we_n;

    parameter BASE_RAM_INIT_FILE = "/tmp/main.bin";
    parameter EXT_RAM_INIT_FILE  = "/tmp/eram.bin";

    // ========================================================================
    // Clock generation
    // ========================================================================
    initial begin
        clk_50M     = 0;
        clk_11M0592 = 0;
    end

    always #10.000  clk_50M     = ~clk_50M;     // 50MHz (period = 20ns)
    always #45.211  clk_11M0592 = ~clk_11M0592; // 11.0592MHz (unused)

    // ========================================================================
    // Reset and test sequence
    // ========================================================================
    initial begin
        clock_btn = 0;
        reset_btn = 1;          // assert reset
        #200_000;               // wait for PLL lock (~100us should be enough)
        reset_btn = 0;          // release reset → CPU starts from 0x1c000000
    end

    // ========================================================================
    // UART loopback for testing (rxd = txd)
    // ========================================================================
    assign rxd = txd;

    // ========================================================================
    // DUT instantiation
    // ========================================================================
    thinpad_top #(.FAST_SIM(1)) dut (
        .clk_50M        (clk_50M),
        .clk_11M0592    (clk_11M0592),
        .clock_btn      (clock_btn),
        .reset_btn      (reset_btn),
        .txd            (txd),
        .rxd            (rxd),
        .base_ram_data  (base_ram_data),
        .base_ram_addr  (base_ram_addr),
        .base_ram_be_n  (base_ram_be_n),
        .base_ram_ce_n  (base_ram_ce_n),
        .base_ram_oe_n  (base_ram_oe_n),
        .base_ram_we_n  (base_ram_we_n),
        .ext_ram_data   (ext_ram_data),
        .ext_ram_addr   (ext_ram_addr),
        .ext_ram_be_n   (ext_ram_be_n),
        .ext_ram_ce_n   (ext_ram_ce_n),
        .ext_ram_oe_n   (ext_ram_oe_n),
        .ext_ram_we_n   (ext_ram_we_n)
    );


    // ========================================================================
    // BaseRAM simulation models (2x 16-bit → 32-bit, little-endian byte order)
    // ========================================================================
    sram_model base1 (
        .DataIO  (base_ram_data[15:0]),
        .Address (base_ram_addr[19:0]),
        .OE_n    (base_ram_oe_n),
        .CE_n    (base_ram_ce_n),
        .WE_n    (base_ram_we_n),
        .LB_n    (base_ram_be_n[0]),
        .UB_n    (base_ram_be_n[1])
    );
    sram_model base2 (
        .DataIO  (base_ram_data[31:16]),
        .Address (base_ram_addr[19:0]),
        .OE_n    (base_ram_oe_n),
        .CE_n    (base_ram_ce_n),
        .WE_n    (base_ram_we_n),
        .LB_n    (base_ram_be_n[2]),
        .UB_n    (base_ram_be_n[3])
    );

    // ========================================================================
    // ExtRAM simulation models (2x 16-bit → 32-bit, little-endian byte order)
    // ========================================================================
    sram_model ext1 (
        .DataIO  (ext_ram_data[15:0]),
        .Address (ext_ram_addr[19:0]),
        .OE_n    (ext_ram_oe_n),
        .CE_n    (ext_ram_ce_n),
        .WE_n    (ext_ram_we_n),
        .LB_n    (ext_ram_be_n[0]),
        .UB_n    (ext_ram_be_n[1])
    );
    sram_model ext2 (
        .DataIO  (ext_ram_data[31:16]),
        .Address (ext_ram_addr[19:0]),
        .OE_n    (ext_ram_oe_n),
        .CE_n    (ext_ram_ce_n),
        .WE_n    (ext_ram_we_n),
        .LB_n    (ext_ram_be_n[2]),
        .UB_n    (ext_ram_be_n[3])
    );

    // ========================================================================
    // Load BaseRAM from binary file
    // SRAM 32-bit data is passed through unchanged (off-chip wiring handles byte order)
    // ========================================================================
    initial begin
        reg [31:0] tmp_array[0:1048575];
        integer fd, n_words, i;
        fd = $fopen(BASE_RAM_INIT_FILE, "rb");
        if (!fd) begin
            n_words = 0;
            $display("[TB] Failed to open BaseRAM init file: %s", BASE_RAM_INIT_FILE);
        end else begin
            n_words = $fread(tmp_array, fd) / 4;
            $fclose(fd);
            $display("[TB] BaseRAM loaded: %d words (0x%05x bytes)", n_words, n_words * 4);
        end
        for (i = 0; i < n_words; i = i + 1) begin
            // Vivado XSim $fread: 1st file byte → MSB [31:24], 4th → LSB [7:0]
            // SRAM lane 0 (bus[7:0]) gets the 1st file byte for correct 32-bit word
            base1.mem_array0[i] = tmp_array[i][24+:8];  // [31:24]=1st byte → lane 0
            base1.mem_array1[i] = tmp_array[i][16+:8];  // [23:16]=2nd byte → lane 1
            base2.mem_array0[i] = tmp_array[i][8+:8];   // [15:8] =3rd byte → lane 2
            base2.mem_array1[i] = tmp_array[i][0+:8];   // [7:0]  =4th byte → lane 3
        end
    end

    // ========================================================================
    // Load ExtRAM from binary file
    // ========================================================================
    initial begin
        reg [31:0] tmp_array[0:1048575];
        integer fd, n_words, i;
        fd = $fopen(EXT_RAM_INIT_FILE, "rb");
        if (!fd) begin
            n_words = 0;
            $display("[TB] Failed to open ExtRAM init file: %s", EXT_RAM_INIT_FILE);
        end else begin
            n_words = $fread(tmp_array, fd) / 4;
            $fclose(fd);
            $display("[TB] ExtRAM loaded: %d words (0x%05x bytes)", n_words, n_words * 4);
        end
        for (i = 0; i < n_words; i = i + 1) begin
            ext1.mem_array0[i] = tmp_array[i][24+:8];
            ext1.mem_array1[i] = tmp_array[i][16+:8];
            ext2.mem_array0[i] = tmp_array[i][8+:8];
            ext2.mem_array1[i] = tmp_array[i][0+:8];
        end
    end

    // ========================================================================
    // UART monitor — decode txd and print to terminal
    // Matches FAST_SIM=1 mode: 1 bit per cpu_clk cycle
    // ========================================================================
    wire cpu_clk_mon = dut.u_pll.clk_out1;

    reg [3:0]  mon_state;
    reg [7:0]  mon_byte;
    reg [3:0]  mon_bit;

    always @(posedge cpu_clk_mon) begin
        case (mon_state)
            0: begin  // idle, wait for start bit
                if (txd == 1'b0) begin
                    mon_state <= 1;
                    mon_bit   <= 0;
                end
            end
            1: begin  // sample 8 data bits
                mon_byte[mon_bit] <= txd;
                mon_bit <= mon_bit + 4'd1;
                if (mon_bit == 4'd7)
                    mon_state <= 2;
            end
            2: begin  // stop bit
                if (txd == 1'b1)
                    $write("%c", mon_byte);
                mon_state <= 0;
            end
            default: mon_state <= 0;
        endcase
    end

endmodule
