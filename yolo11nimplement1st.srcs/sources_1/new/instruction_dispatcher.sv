//------------------------------------------------------------------------------
// File       : instruction_dispatcher.sv
// Module     : instruction_dispatcher
// Project    : YOLO11n Custom INT8 Accelerator (V2.2 Decoupled Command Queues)
// Description: Module 6 Command Processor & Multi-Engine Descriptor Queues.
//              Accepts memory-mapped AXI4-Lite configuration packets from the
//              ARM CPU and enqueues decoupled tile descriptors into three
//              independent depth-4 FIFOs:
//                1. DMA-Read Queue  (src_addr, rd_beats)
//                2. Compute Queue   (geometry, stride/pad, weight_buf_sel)
//                3. VPU+DMA-Wr Queue(dst_addr, wr_beats, bias/mult/shift/zp)
//------------------------------------------------------------------------------

`timescale 1ns / 1ps
`default_nettype none

module instruction_dispatcher #(
    parameter int AXI_ADDR_WIDTH = 32,
    parameter int AXI_DATA_WIDTH = 32,
    parameter int NUM_COLS       = 8,
    parameter int CMD_Q_DEPTH    = 4
)(
    input  wire                               clk,
    input  wire                               rst,

    //--------------------------------------------------------------------------
    // AXI4-Lite Slave Interface (From ARM Processing System)
    //--------------------------------------------------------------------------
    input  wire [AXI_ADDR_WIDTH-1:0]          s_axi_awaddr,
    input  wire                               s_axi_awvalid,
    output logic                              s_axi_awready,

    input  wire [AXI_DATA_WIDTH-1:0]          s_axi_wdata,
    input  wire [3:0]                         s_axi_wstrb,
    input  wire                               s_axi_wvalid,
    output logic                              s_axi_wready,

    output logic [1:0]                        s_axi_bresp,
    output logic                              s_axi_bvalid,
    input  wire                               s_axi_bready,

    input  wire [AXI_ADDR_WIDTH-1:0]          s_axi_araddr,
    input  wire                               s_axi_arvalid,
    output logic                              s_axi_arready,

    output logic [AXI_DATA_WIDTH-1:0]         s_axi_rdata,
    output logic [1:0]                        s_axi_rresp,
    output logic                              s_axi_rvalid,
    input  wire                               s_axi_rready,

    //--------------------------------------------------------------------------
    // Status & Completion Tokens (To/From Module 7 Barrier)
    //--------------------------------------------------------------------------
    input  wire                               all_tiles_done_pulse,
    input  wire                               engines_busy,
    output logic                              soft_reset_out,
    output logic                              accel_busy,
    output logic                              accel_irq,

    //--------------------------------------------------------------------------
    // Queue A: DMA-Read Descriptor Head
    //--------------------------------------------------------------------------
    output wire                               rd_q_empty,
    input  wire                               rd_q_pop,
    output wire [31:0]                        cfg_dma_src_addr,
    output wire [15:0]                        cfg_dma_beats,

    //--------------------------------------------------------------------------
    // Queue B: Compute (AGU + MXU) Descriptor Head
    //--------------------------------------------------------------------------
    output wire                               comp_q_empty,
    input  wire                               comp_q_pop,
    output wire [18:0]                        cfg_plane_stride,
    output wire [9:0]                         cfg_h_in,
    output wire [9:0]                         cfg_w_in,
    output wire [9:0]                         cfg_h_out,
    output wire [9:0]                         cfg_w_out,
    output wire [9:0]                         cfg_c_in,
    output wire [1:0]                         cfg_stride,
    output wire [1:0]                         cfg_pad,
    output wire                               cfg_weight_buf_sel,

    //--------------------------------------------------------------------------
    // Queue C: VPU + DMA-Write Descriptor Head
    //--------------------------------------------------------------------------
    output wire                               wr_q_empty,
    input  wire                               wr_q_pop,
    output wire [31:0]                        cfg_dma_dst_addr,
    output wire [15:0]                        cfg_dma_wr_beats,
    output wire signed [NUM_COLS-1:0][31:0]   cfg_bias,
    output wire signed [NUM_COLS-1:0][15:0]   cfg_mult,
    output wire [NUM_COLS-1:0][4:0]           cfg_shift,
    output wire signed [NUM_COLS-1:0][7:0]    cfg_zero_point
);

    localparam int Q_ADDR_W = $clog2(CMD_Q_DEPTH);
    localparam int Q_CNT_W  = $clog2(CMD_Q_DEPTH + 1);

    // Register Map Offsets
    localparam [7:0] REG_CONTROL    = 8'h00; // [0]=Enqueue Tile, [1]=Soft Reset, [2]=Weight Bank Sel
    localparam [7:0] REG_STATUS     = 8'h04; // [0]=Busy, [1]=Queue Full, [2]=IRQ Done
    localparam [7:0] REG_SRC_ADDR   = 8'h10;
    localparam [7:0] REG_DST_ADDR   = 8'h14;
    localparam [7:0] REG_BEATS      = 8'h18;
    localparam [7:0] REG_GEO_IN     = 8'h20; // [9:0]=H_in, [25:16]=W_in
    localparam [7:0] REG_GEO_OUT    = 8'h24; // [9:0]=H_out, [25:16]=W_out
    localparam [7:0] REG_CHANNELS   = 8'h28; // [9:0]=C_in, [13:12]=Stride, [15:14]=Pad
    localparam [7:0] REG_QUANT_CFG  = 8'h30; // [15:0]=Mult, [20:16]=Shift, [31:24]=ZP
    localparam [7:0] REG_BIAS_BASE  = 8'h40; // 0x40..0x5C: 8x 32-bit Column Biases

    // CPU Staging Registers
    logic [31:0]                       reg_src_addr_q;
    logic [31:0]                       reg_dst_addr_q;
    logic [15:0]                       reg_beats_q;
    logic [9:0]                        reg_h_in_q, reg_w_in_q;
    logic [9:0]                        reg_h_out_q, reg_w_out_q;
    logic [9:0]                        reg_c_in_q;
    logic [1:0]                        reg_stride_q, reg_pad_q;
    logic signed [15:0]                reg_mult_q;
    logic [4:0]                        reg_shift_q;
    logic signed [7:0]                 reg_zp_q;
    logic signed [NUM_COLS-1:0][31:0]  reg_bias_q;

    // Packed Descriptor Structs for Each Engine Queue
    typedef struct packed {
        logic [31:0] src_addr;
        logic [15:0] rd_beats;
    } rd_desc_t;

    typedef struct packed {
        logic [18:0] plane_stride;
        logic [9:0]  h_in;
        logic [9:0]  w_in;
        logic [9:0]  h_out;
        logic [9:0]  w_out;
        logic [9:0]  c_in;
        logic [1:0]  stride;
        logic [1:0]  pad;
        logic        weight_buf_sel;
    } comp_desc_t;

    typedef struct packed {
        logic [31:0]                      dst_addr;
        logic [15:0]                      wr_beats;
        logic signed [NUM_COLS-1:0][31:0] bias;
        logic signed [15:0]               mult;
        logic [4:0]                       shift;
        logic signed [7:0]                zp;
    } wr_desc_t;

    // Queue Storage & Pointers
    rd_desc_t   rd_mem   [0:CMD_Q_DEPTH-1];
    comp_desc_t comp_mem [0:CMD_Q_DEPTH-1];
    wr_desc_t   wr_mem   [0:CMD_Q_DEPTH-1];

    logic [Q_ADDR_W-1:0] rd_wr_ptr_q,   rd_rd_ptr_q;
    logic [Q_CNT_W-1:0]  rd_count_q;

    logic [Q_ADDR_W-1:0] comp_wr_ptr_q, comp_rd_ptr_q;
    logic [Q_CNT_W-1:0]  comp_count_q;

    logic [Q_ADDR_W-1:0] wr_wr_ptr_q,   wr_rd_ptr_q;
    logic [Q_CNT_W-1:0]  wr_count_q;

    wire rd_q_full   = (rd_count_q   == Q_CNT_W'(CMD_Q_DEPTH));
    wire comp_q_full = (comp_count_q == Q_CNT_W'(CMD_Q_DEPTH));
    wire wr_q_full   = (wr_count_q   == Q_CNT_W'(CMD_Q_DEPTH));
    wire any_q_full  = rd_q_full || comp_q_full || wr_q_full;

    assign rd_q_empty   = (rd_count_q   == '0);
    assign comp_q_empty = (comp_count_q == '0);
    assign wr_q_empty   = (wr_count_q   == '0);

    // Enqueue strobe when CPU writes REG_CONTROL[0] = 1
    logic enqueue_pulse;
    logic enqueue_w_sel;

    wire do_enq = enqueue_pulse && !any_q_full;

    // AXI-Lite Write FSM & Register Staging
    always_ff @(posedge clk) begin
        if (rst) begin
            s_axi_awready  <= 1'b0;
            s_axi_wready   <= 1'b0;
            s_axi_bvalid   <= 1'b0;
            s_axi_bresp    <= 2'b00;
            enqueue_pulse  <= 1'b0;
            enqueue_w_sel  <= 1'b0;
            soft_reset_out <= 1'b0;
            if (all_tiles_done_pulse && rd_q_empty && comp_q_empty && wr_q_empty && !engines_busy) begin
                
                accel_irq <= 1'b1;
            
            end
            reg_src_addr_q <= '0;
            reg_dst_addr_q <= '0;
            reg_beats_q    <= '0;
            reg_h_in_q     <= 10'd8;
            reg_w_in_q     <= 10'd8;
            reg_h_out_q    <= 10'd4;
            reg_w_out_q    <= 10'd4;
            reg_c_in_q     <= 10'd64;
            reg_stride_q   <= 2'd2;
            reg_pad_q      <= 2'd1;
            reg_mult_q     <= 16'sd1;
            reg_shift_q    <= 5'd8;
            reg_zp_q       <= 8'sd0;
            reg_bias_q     <= '0;
        end else begin
            enqueue_pulse  <= 1'b0;
            soft_reset_out <= 1'b0;

            if (all_tiles_done_pulse && rd_q_empty && comp_q_empty && wr_q_empty) begin
                accel_irq <= 1'b1;
            end

            if (!s_axi_awready && s_axi_awvalid && s_axi_wvalid) begin
                s_axi_awready <= 1'b1;
                s_axi_wready  <= 1'b1;
                s_axi_bvalid  <= 1'b1;

                case (s_axi_awaddr[7:0])
                    REG_CONTROL: begin
                        if (s_axi_wdata[1]) begin
                            soft_reset_out <= 1'b1;
                            accel_irq      <= 1'b0;
                        end else if (s_axi_wdata[0] && !any_q_full) begin
                            enqueue_pulse <= 1'b1;
                            enqueue_w_sel <= s_axi_wdata[2];
                            accel_irq     <= 1'b0;
                        end
                    end
                    REG_SRC_ADDR:  reg_src_addr_q <= s_axi_wdata;
                    REG_DST_ADDR:  reg_dst_addr_q <= s_axi_wdata;
                    REG_BEATS:     reg_beats_q    <= s_axi_wdata[15:0];
                    REG_GEO_IN: begin
                        reg_h_in_q <= s_axi_wdata[9:0];
                        reg_w_in_q <= s_axi_wdata[25:16];
                    end
                    REG_GEO_OUT: begin
                        reg_h_out_q <= s_axi_wdata[9:0];
                        reg_w_out_q <= s_axi_wdata[25:16];
                    end
                    REG_CHANNELS: begin
                        reg_c_in_q   <= s_axi_wdata[9:0];
                        reg_stride_q <= s_axi_wdata[13:12];
                        reg_pad_q    <= s_axi_wdata[15:14];
                    end
                    REG_QUANT_CFG: begin
                        reg_mult_q  <= s_axi_wdata[15:0];
                        reg_shift_q <= s_axi_wdata[20:16];
                        reg_zp_q    <= s_axi_wdata[31:24];
                    end
                    default: begin
                        if (s_axi_awaddr[7:0] >= REG_BIAS_BASE &&
                            s_axi_awaddr[7:0] <= (REG_BIAS_BASE + 8'h1C)) begin
                            int col_idx;
                            col_idx = (s_axi_awaddr[7:0] - REG_BIAS_BASE) >> 2;
                            if (col_idx < NUM_COLS) begin
                                reg_bias_q[col_idx] <= s_axi_wdata;
                            end
                        end
                    end
                endcase
            end else begin
                s_axi_awready <= 1'b0;
                s_axi_wready  <= 1'b0;
                if (s_axi_bvalid && s_axi_bready) begin
                    s_axi_bvalid <= 1'b0;
                end
            end
        end
    end

    // Parallel Push / Independent Pop for All 3 Command Queues
    wire do_rd_pop   = rd_q_pop   && !rd_q_empty;
    wire do_comp_pop = comp_q_pop && !comp_q_empty;
    wire do_wr_pop   = wr_q_pop   && !wr_q_empty;

    always_ff @(posedge clk) begin
        if (rst || soft_reset_out) begin
            rd_wr_ptr_q   <= '0;
            rd_rd_ptr_q   <= '0;
            rd_count_q    <= '0;
            comp_wr_ptr_q <= '0;
            comp_rd_ptr_q <= '0;
            comp_count_q  <= '0;
            wr_wr_ptr_q   <= '0;
            wr_rd_ptr_q   <= '0;
            wr_count_q    <= '0;
        end else begin
            // Write snapshot on enqueue
            if (do_enq) begin
                rd_mem[rd_wr_ptr_q] <= '{
                    src_addr: reg_src_addr_q,
                    rd_beats: reg_beats_q
                };
                comp_mem[comp_wr_ptr_q] <= '{
                    plane_stride:   19'(reg_h_in_q * reg_w_in_q),
                    h_in:           reg_h_in_q,
                    w_in:           reg_w_in_q,
                    h_out:          reg_h_out_q,
                    w_out:          reg_w_out_q,
                    c_in:           reg_c_in_q,
                    stride:         reg_stride_q,
                    pad:            reg_pad_q,
                    weight_buf_sel: enqueue_w_sel
                };
                wr_mem[wr_wr_ptr_q] <= '{
                    dst_addr: reg_dst_addr_q,
                    wr_beats: 16'(reg_h_out_q * reg_w_out_q),
                    bias:     reg_bias_q,
                    mult:     reg_mult_q,
                    shift:    reg_shift_q,
                    zp:       reg_zp_q
                };

                rd_wr_ptr_q   <= rd_wr_ptr_q   + 1'b1;
                comp_wr_ptr_q <= comp_wr_ptr_q + 1'b1;
                wr_wr_ptr_q   <= wr_wr_ptr_q   + 1'b1;
            end

            // Independent read pointers
            if (do_rd_pop)   rd_rd_ptr_q   <= rd_rd_ptr_q   + 1'b1;
            if (do_comp_pop) comp_rd_ptr_q <= comp_rd_ptr_q + 1'b1;
            if (do_wr_pop)   wr_rd_ptr_q   <= wr_rd_ptr_q   + 1'b1;

            // Race-safe occupancy counters
            case ({do_enq, do_rd_pop})
                2'b10:   rd_count_q <= rd_count_q + 1'b1;
                2'b01:   rd_count_q <= rd_count_q - 1'b1;
                default: rd_count_q <= rd_count_q;
            endcase

            case ({do_enq, do_comp_pop})
                2'b10:   comp_count_q <= comp_count_q + 1'b1;
                2'b01:   comp_count_q <= comp_count_q - 1'b1;
                default: comp_count_q <= comp_count_q;
            endcase

            case ({do_enq, do_wr_pop})
                2'b10:   wr_count_q <= wr_count_q + 1'b1;
                2'b01:   wr_count_q <= wr_count_q - 1'b1;
                default: wr_count_q <= wr_count_q;
            endcase
        end
    end

    assign accel_busy = engines_busy || !rd_q_empty || !comp_q_empty || !wr_q_empty || enqueue_pulse;

    // Expose Head Entry of Each Queue Combinationally (FWFT)
    rd_desc_t   rd_head;
    comp_desc_t comp_head;
    wr_desc_t   wr_head;

    assign rd_head   = rd_mem[rd_rd_ptr_q];
    assign comp_head = comp_mem[comp_rd_ptr_q];
    assign wr_head   = wr_mem[wr_rd_ptr_q];

    assign cfg_dma_src_addr   = rd_head.src_addr;
    assign cfg_dma_beats      = rd_head.rd_beats;

    assign cfg_plane_stride   = comp_head.plane_stride;
    assign cfg_h_in           = comp_head.h_in;
    assign cfg_w_in           = comp_head.w_in;
    assign cfg_h_out          = comp_head.h_out;
    assign cfg_w_out          = comp_head.w_out;
    assign cfg_c_in           = comp_head.c_in;
    assign cfg_stride         = comp_head.stride;
    assign cfg_pad            = comp_head.pad;
    assign cfg_weight_buf_sel = comp_head.weight_buf_sel;

    assign cfg_dma_dst_addr   = wr_head.dst_addr;
    assign cfg_dma_wr_beats   = wr_head.wr_beats;
    assign cfg_bias           = wr_head.bias;

    genvar c;
generate
    for (c = 0; c < NUM_COLS; c++) begin : gen_quant_broadcast
        assign cfg_mult[c]       = wr_head.mult;
        assign cfg_shift[c]      = wr_head.shift;
        assign cfg_zero_point[c] = wr_head.zp;
    end
endgenerate

    // AXI-Lite Read Responder
    always_ff @(posedge clk) begin
        if (rst) begin
            s_axi_arready <= 1'b0;
            s_axi_rvalid  <= 1'b0;
            s_axi_rdata   <= '0;
            s_axi_rresp   <= 2'b00;
        end else begin
            if (!s_axi_arready && s_axi_arvalid) begin
                s_axi_arready <= 1'b1;
                s_axi_rvalid  <= 1'b1;
                case (s_axi_araddr[7:0])
                    REG_STATUS:   s_axi_rdata <= {29'd0, accel_irq, any_q_full, accel_busy};
                    REG_SRC_ADDR: s_axi_rdata <= reg_src_addr_q;
                    REG_DST_ADDR: s_axi_rdata <= reg_dst_addr_q;
                    default:      s_axi_rdata <= 32'hDEAD_BEEF;
                endcase
            end else begin
                s_axi_arready <= 1'b0;
                if (s_axi_rvalid && s_axi_rready) begin
                    s_axi_rvalid <= 1'b0;
                end
            end
        end
    end

endmodule
`default_nettype wire