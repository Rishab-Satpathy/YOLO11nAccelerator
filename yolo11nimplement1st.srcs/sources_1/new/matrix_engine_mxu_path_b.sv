`timescale 1ns / 1ps
`default_nettype none

module matrix_engine_mxu_path_b #(
    parameter int NUM_COLS        = 8,  // 8 parallel output channels (144 MACs total)
    parameter int TAPS            = 18, // 9 spatial taps x 2 channel streams
    parameter int RES_FIFO_DEPTH  = 16, // LUTRAM depth (same LUT cost as depth 4)
    parameter int PE_PIPE_LATENCY = 4   // S1 mul + S2 add + S3 add + S4 acc/out
)(
    input  wire                               clk,
    input  wire                               rst_n,
    input  wire                               clear_acc,

    //--------------------------------------------------------------------------
    // Module 1/3 Elastic Handshake & Control Interface
    //--------------------------------------------------------------------------
    input  wire                               agu_req_in,       // New batch valid
    output logic                              agu_ack_out,      // Accepted handshake
    input  wire                               agu_row_last_in,  // Terminal beat flag
    input  wire [8:0]                         pad_mask_s0_in,   // Halo mask Stream 0
    input  wire [8:0]                         pad_mask_s1_in,   // Halo mask Stream 1

    //--------------------------------------------------------------------------
    // Module 3 (SRAM Scratchpad) 18-Tap Activation Data Bus
    //--------------------------------------------------------------------------
    input  wire signed [8:0][7:0]             act_stream_0_in,  // Lower channel half
    input  wire signed [8:0][7:0]             act_stream_1_in,  // Upper channel half

    //--------------------------------------------------------------------------
    // Ping-Pong Weight Ring Buffer Configuration Interface
    //--------------------------------------------------------------------------
    input  wire [NUM_COLS-1:0]                weight_wr_en,
    input  wire                               weight_wr_buf_sel, // 0 = Ping, 1 = Pong
    input  wire [4:0]                         weight_wr_addr,
    input  wire signed [TAPS-1:0][7:0]        weight_wr_data,
    input  wire                               weight_rd_buf_sel, // Active bank for compute

    //--------------------------------------------------------------------------
    // Module 4 (VPU) Elastic Valid/Ready Interface
    //--------------------------------------------------------------------------
    input  wire                               vpu_ready_in,     // Downstream backpressure
    output logic                              mxu_valid_out,    // 8 output pixels valid
    output logic signed [NUM_COLS-1:0][31:0]  mxu_data_out      // 8 finished 32-bit sums
);

    // Reserve PE_PIPE_LATENCY + 1 slots so in-flight beats always drain safely
    localparam int RES_FIFO_WIDTH        = NUM_COLS * 32;
    localparam int RES_ALMOST_FULL_THRES = RES_FIFO_DEPTH - (PE_PIPE_LATENCY + 1);

    //--------------------------------------------------------------------------
    // 1. Elastic Headroom Handshake Dispatcher (Decoupled from vpu_ready_in)
    //--------------------------------------------------------------------------
    logic fifo_almost_full;
    logic fifo_full;
    logic fifo_empty;

    wire mxu_in_ready = !fifo_almost_full;
    wire step_active  = agu_req_in && mxu_in_ready;

    assign agu_ack_out = step_active;

    //--------------------------------------------------------------------------
    // 2. Halo Zero-Padding Mask Application
    //--------------------------------------------------------------------------
    logic signed [TAPS-1:0][7:0] act_masked_bus;

    always_comb begin
        for (int t = 0; t < 9; t++) begin
            act_masked_bus[t]     = pad_mask_s0_in[t] ? 8'sd0 : act_stream_0_in[t];
            act_masked_bus[t + 9] = pad_mask_s1_in[t] ? 8'sd0 : act_stream_1_in[t];
        end
    end

    //--------------------------------------------------------------------------
    // 3. Parallel Columns (8 Filter Columns x 18 Taps = 144 MACs)
    //--------------------------------------------------------------------------
    logic signed [TAPS-1:0][7:0]      col_weights   [NUM_COLS];
    logic [NUM_COLS-1:0]              col_valid_out;
    logic signed [NUM_COLS-1:0][31:0] pe_data_out;

    genvar c;
    generate
        for (c = 0; c < NUM_COLS; c++) begin : gen_columns

            weight_ring_buffer #(
                .TAPS       (TAPS),
                .DEPTH      (32),
                .ADDR_WIDTH (5)
            ) u_weight_ring (
                .clk        (clk),
                .rst_n      (rst_n),
                .wr_en      (weight_wr_en[c]),
                .wr_buf_sel (weight_wr_buf_sel),
                .wr_addr    (weight_wr_addr),
                .wr_data    (weight_wr_data),
                .rd_buf_sel (weight_rd_buf_sel),
                .step_en    (step_active),
                .rewind     (agu_row_last_in && step_active),
                .weight_out (col_weights[c])
            );

            pe_column_18tap #(
                .TAPS       (TAPS)
            ) u_pe_col (
                .clk         (clk),
                .rst_n       (rst_n),
                .en          (1'b1),
                .valid_in    (step_active),
                .row_last_in (agu_row_last_in),
                .clear_acc   (clear_acc),
                .act_in      (act_masked_bus),
                .weight_in   (col_weights[c]),
                .valid_out   (col_valid_out[c]),
                .out_data    (pe_data_out[c])
            );

        end
    endgenerate

    //--------------------------------------------------------------------------
    // 4. MXU -> VPU Elastic Result FIFO (Packs Complete 8-Column Vector)
    //--------------------------------------------------------------------------
    logic [RES_FIFO_WIDTH-1:0] fifo_wr_data;
    logic [RES_FIFO_WIDTH-1:0] fifo_rd_data;

    always_comb begin
        for (int i = 0; i < NUM_COLS; i++) begin
            fifo_wr_data[i*32 +: 32] = pe_data_out[i];
            mxu_data_out[i]          = $signed(fifo_rd_data[i*32 +: 32]);
        end
    end

    mxu_result_fifo #(
        .DATA_WIDTH         (RES_FIFO_WIDTH),
        .DEPTH              (RES_FIFO_DEPTH),
        .ALMOST_FULL_THRESH (RES_ALMOST_FULL_THRES)
    ) u_res_fifo (
        .clk         (clk),
        .rst_n       (rst_n),
        .wr_valid    (col_valid_out[0]),
        .wr_data     (fifo_wr_data),
        .almost_full (fifo_almost_full),
        .full        (fifo_full),
        .rd_valid    (mxu_valid_out),
        .rd_ready    (vpu_ready_in),
        .rd_data     (fifo_rd_data),
        .empty       (fifo_empty)
    );

endmodule
`default_nettype wire