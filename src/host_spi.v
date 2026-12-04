// host_spi.v: the host link (R2), an SPI mode-0 target oversampled by clk,
// and its command FSM (docs/microarch.md §4). It turns SPI transactions into
// the one-cycle host strobes of core.v.
//
// HOST_SCK, HOST_CS_n and HOST_MOSI pass through a 2-flop synchronizer; SCK
// gets a third flop for edge detection (CS_n is used as a level). R2 keeps every SCK phase >= 60 ns,
// so each phase is seen in at least 3 clk samples.
//
// Transaction: CS_n low, command byte, arguments, CS_n high. MSB first.
//   0x01 WRITE_REG  addr d0..d3 [...]          0x02 READ_REG  addr dummy -> d0..d3 [...]
//   0x03 WRITE_IMEM addr i0..i3 [...]          0x04 READ_IMEM addr dummy -> i0..i3 [...]
//   0x05 WRITE_DMEM ahi alo w0..w3 [...]       0x06 READ_DMEM ahi alo dummy -> w0..w3 [...]
//   0x10+e TX_PUSH  w0..w3 [...]               0x20+e RX_POP  dummy -> w0..w3 [...]
// Register, IMEM and DMEM addresses increment after each complete word. Any
// other command byte makes the rest of the transaction ignored. A partial word
// at CS_n rise is dropped. MISO is 0 except while a read word is shifting out.
//
// MISO (uo_out[0]) is miso_sh[31], a flop: it changes 3 clk after the SCK
// rising edge reaches the pad at most (2 synchronizer flops and the shift),
// at least 2 clk after it, which gives R2's 75 ns / 40 ns at 50 MHz.
//
// Write actions fire in the cycle after the 32nd bit of a word is detected.
// Read data: READ_REG takes core's combinational reg_rdata at the word
// boundary; READ_IMEM / READ_DMEM strobe the memory read at the SCK edge
// before the boundary and hold the word (one-cycle memory latency).
// RX_POP peeks at the FIFO head at the boundary (0 if empty) and commits at the
// word's first SCK rising edge, when the host takes its MSB: it pops the word,
// or, if the FIFO was empty at the peek, sets RXUNF without popping. A read
// ends with one more boundary after its last word; that peek is never
// committed, so no word is lost. (The extra READ_REG word read there has no side
// effect, and core drops an IMEM/DMEM read of an enabled engine's bank.)
`default_nettype none

module host_spi (
    input  wire        clk,
    input  wire        rst_n,
    // ---- pads (raw)
    input  wire        sck,
    input  wire        cs_n,
    input  wire        mosi,
    output wire        miso,
    // ---- core host strobes
    output reg         reg_we,
    output wire [7:0]  reg_addr,
    output wire [31:0] reg_wdata,
    input  wire [31:0] reg_rdata,
    output reg         imem_we,
    output reg         imem_re,
    output wire [7:0]  imem_addr,
    output wire [31:0] imem_wdata,
    input  wire [31:0] imem_rdata,
    output reg         dmem_hwe,
    output reg         dmem_hre,
    output wire [9:0]  dmem_haddr,
    output wire [31:0] dmem_hwdata,
    input  wire [31:0] dmem_hrdata,
    output reg         h_txpush,
    output wire [1:0]  h_txpush_e,
    output wire [31:0] h_txpush_data,
    output reg         h_rxpop,         // pop the head of RX FIFO h_rxpop_e
    output reg         h_rxunf,         // underflow: set RXUNF, no pop
    output wire [1:0]  h_rxpop_e,
    input  wire [31:0] h_rxpop_data,    // head of that FIFO, 0 if empty
    input  wire        h_rx_empty
);
    // ------------------------------------------------------------ input sync
    reg [2:0] sck_s;
    reg [1:0] cs_s;
    reg [1:0] mosi_s;
    always @(posedge clk) begin
        if (!rst_n) begin
            sck_s <= 3'b000; cs_s <= 2'b11; mosi_s <= 2'b00;
        end else begin
            sck_s  <= {sck_s[1:0], sck};
            cs_s   <= {cs_s[0], cs_n};
            mosi_s <= {mosi_s[0], mosi};
        end
    end
    wire sel  = !cs_s[1];
    wire rise = sel && sck_s[1] && !sck_s[2];
    wire din  = mosi_s[1];

    // ------------------------------------------------------------ FSM
    localparam [2:0] S_IDLE = 3'd0, S_CMD = 3'd1, S_ADDR = 3'd2, S_DUMMY = 3'd3,
                     S_WDATA = 3'd4, S_RDATA = 3'd5, S_IGNORE = 3'd6;
    // command kinds
    localparam [2:0] K_REG = 3'd0, K_IMEM = 3'd1, K_DMEM = 3'd2, K_FIFO = 3'd3;

    reg [2:0]  st;
    reg [2:0]  kind;
    reg        rd;              // read command
    reg [1:0]  eng;             // FIFO commands: engine
    reg        ahi;             // DMEM: the high address byte is next
    reg [4:0]  cnt;             // bits of the current byte / word so far
    reg [30:0] sh;              // MOSI shift register (the 32nd bit is din)
    reg [9:0]  addr;
    reg [31:0] wword;           // completed write word
    reg [31:0] miso_sh;
    reg [31:0] rbuf;            // memory read word
    reg        rbuf_ld;         // capture the memory read word this cycle
    reg        wr_inc;          // a write strobe is out: step the address after it
    reg        pk;              // RX_POP: a peeked word waits for its first SCK edge
    reg        pk_empty;        // the FIFO was empty at the peek

    wire [31:0] sh_n  = {sh[30:0], din};
    wire        last8 = cnt == 5'd7;
    wire        last32 = cnt == 5'd31;

    // the word a read command shifts out next
    wire [31:0] rword = (kind == K_REG)  ? reg_rdata :
                        (kind == K_FIFO) ? h_rxpop_data : rbuf;
    wire boundary = rise && ((st == S_DUMMY && last8) || (st == S_RDATA && last32));
    // memory read one SCK edge before the boundary
    wire pre = rise && (kind == K_IMEM || kind == K_DMEM) &&
               ((st == S_DUMMY && cnt == 5'd6) || (st == S_RDATA && cnt == 5'd30));

    assign h_rxpop_e = eng;
    assign reg_addr  = addr[7:0];
    assign imem_addr = addr[7:0];
    assign dmem_haddr = addr;
    assign imem_wdata = wword;
    assign reg_wdata  = wword;
    assign dmem_hwdata = wword;
    assign h_txpush_e = eng;
    assign h_txpush_data = wword;
    assign miso = miso_sh[31];

    always @(posedge clk) begin
        if (!rst_n) begin
            st <= S_IDLE; kind <= K_REG; rd <= 1'b0; eng <= 2'd0; ahi <= 1'b0;
            cnt <= 5'd0; sh <= 31'd0; addr <= 10'd0; wword <= 32'd0;
            miso_sh <= 32'd0; rbuf <= 32'd0; rbuf_ld <= 1'b0; wr_inc <= 1'b0;
            pk <= 1'b0; pk_empty <= 1'b0; h_rxpop <= 1'b0; h_rxunf <= 1'b0;
            reg_we <= 1'b0; imem_we <= 1'b0; imem_re <= 1'b0;
            dmem_hwe <= 1'b0; dmem_hre <= 1'b0; h_txpush <= 1'b0;
        end else begin
            // one-cycle strobes
            reg_we <= 1'b0; imem_we <= 1'b0; imem_re <= 1'b0;
            dmem_hwe <= 1'b0; dmem_hre <= 1'b0; h_txpush <= 1'b0;
            h_rxpop <= 1'b0; h_rxunf <= 1'b0;
            rbuf_ld <= imem_re || dmem_hre;
            if (rbuf_ld) rbuf <= (kind == K_IMEM) ? imem_rdata : dmem_hrdata;
            // a write strobe goes out with its own word's address, which then steps
            wr_inc <= 1'b0;
            if (wr_inc) addr <= addr + 10'd1;

            if (!sel) begin
                st <= S_IDLE; cnt <= 5'd0; miso_sh <= 32'd0; pk <= 1'b0;
            end else begin
                if (st == S_IDLE) begin st <= S_CMD; cnt <= 5'd0; end
                if (pre) begin
                    imem_re  <= kind == K_IMEM;
                    dmem_hre <= kind == K_DMEM;
                end
                if (rise) begin
                    sh  <= sh_n[30:0];
                    cnt <= cnt + 5'd1;
                    if (st == S_RDATA) miso_sh <= {miso_sh[30:0], 1'b0};
                    if (pk) begin                        // the host takes the peeked word
                        pk <= 1'b0;
                        h_rxpop <= !pk_empty;
                        h_rxunf <= pk_empty;
                    end
                    if (boundary && kind == K_FIFO) begin
                        pk <= 1'b1;
                        pk_empty <= h_rx_empty;
                    end
                    case (st)
                    S_IDLE, S_CMD: if (last8) begin
                        cnt <= 5'd0;
                        rd  <= 1'b0;
                        casez (sh_n[7:0])
                        8'h01, 8'h02: begin kind <= K_REG;  rd <= sh_n[1]; st <= S_ADDR; ahi <= 1'b0; end
                        8'h03, 8'h04: begin kind <= K_IMEM; rd <= sh_n[2]; st <= S_ADDR; ahi <= 1'b0; end
                        8'h05, 8'h06: begin kind <= K_DMEM; rd <= sh_n[1]; st <= S_ADDR; ahi <= 1'b1; end
                        8'b0001_00??: begin kind <= K_FIFO; eng <= sh_n[1:0]; st <= S_WDATA; end
                        8'b0010_00??: begin kind <= K_FIFO; eng <= sh_n[1:0]; rd <= 1'b1; st <= S_DUMMY; end
                        default: st <= S_IGNORE;
                        endcase
                    end
                    S_ADDR: if (last8) begin
                        cnt <= 5'd0;
                        if (ahi) begin
                            addr[9:8] <= sh_n[1:0]; ahi <= 1'b0;
                        end else begin
                            addr <= (kind == K_DMEM) ? {addr[9:8], sh_n[7:0]} : {2'b00, sh_n[7:0]};
                            st   <= rd ? S_DUMMY : S_WDATA;
                        end
                    end
                    S_DUMMY: if (last8) begin
                        cnt <= 5'd0; st <= S_RDATA;
                        miso_sh <= rword;
                        addr <= addr + 10'd1;
                    end
                    S_RDATA: if (last32) begin
                        miso_sh <= rword;
                        addr <= addr + 10'd1;
                    end
                    S_WDATA: if (last32) begin
                        wword <= sh_n;
                        wr_inc <= kind != K_FIFO;
                        reg_we   <= kind == K_REG;
                        imem_we  <= kind == K_IMEM;
                        dmem_hwe <= kind == K_DMEM;
                        h_txpush <= kind == K_FIFO;
                    end
                    default: ;                               // S_IGNORE
                    endcase
                end
            end
        end
    end
endmodule

`default_nettype wire
