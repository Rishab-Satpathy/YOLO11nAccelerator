//------------------------------------------------------------------------------
// File       : weight_ring_buffer.sv
// Module     : weight_ring_buffer
// Project    : YOLO11n Custom INT8 Accelerator (V2.1 Ping-Pong Weights)
// Description: Double-buffered (Ping-Pong) 64-entry x 144-bit Distributed RAM
//              (LUTRAM) Weight Ring Buffer.
//              - Bank 0 (Ping): entries 0..31  (buf_sel = 0)
//              - Bank 1 (Pong): entries 32..63 (buf_sel = 1)
//              Allows background preloading of the next output-channel group
//              while the active bank streams zero-latency weights to the PE.
//------------------------------------------------------------------------------

`timescale 1ns / 1ps
`default_nettype none

module weight_ring_buffer #(
    parameter int DEPTH      = 32, // Entries per Ping/Pong bank
    parameter int ADDR_WIDTH = 5,  // $clog2(DEPTH)
    parameter int TAPS       = 18,
    parameter int DATA_BITS  = 8
)(
    input  wire                                     clk,
    input  wire                                     rst_n,      // Active-low sync reset

    // Background Write Port (Preload Side)
    input  wire                                     wr_en,
    input  wire                                     wr_buf_sel, // 0 = Ping, 1 = Pong
    input  wire [ADDR_WIDTH-1:0]                    wr_addr,
    input  wire signed [TAPS-1:0][DATA_BITS-1:0]    wr_data,

    // Active Compute Read Port (MXU Side)
    input  wire                                     rd_buf_sel, // 0 = Ping, 1 = Pong
    input  wire                                     step_en,
    input  wire                                     rewind,     // Rewinds rd_ptr_q to 0 on pixel boundary
    output logic signed [TAPS-1:0][DATA_BITS-1:0]   weight_out
);

    localparam int TOTAL_DEPTH = DEPTH * 2;          // 64 entries total (Ping + Pong)
    localparam int WORD_WIDTH  = TAPS * DATA_BITS;   // 18 * 8 = 144 bits

    // 64x144 Distributed RAM maps to Xilinx SLICEM LUTRAM (RAM64X1D / RAM64M)
    (* ram_style = "distributed" *)
    logic [WORD_WIDTH-1:0] mem [0:TOTAL_DEPTH-1];

    logic [ADDR_WIDTH-1:0] rd_ptr_q;

    // Combine 1-bit bank select MSB with 5-bit local index
    wire [ADDR_WIDTH:0] full_wr_addr = {wr_buf_sel, wr_addr};
    wire [ADDR_WIDTH:0] full_rd_addr = {rd_buf_sel, rd_ptr_q};

    // Synchronous Write Port
    always_ff @(posedge clk) begin
        if (wr_en) begin
            mem[full_wr_addr] <= wr_data;
        end
    end

    // Ring Pointer Counter (Synchronous Reset for clean 7-series timing)
    always_ff @(posedge clk) begin
        if (!rst_n) begin
            rd_ptr_q <= '0;
        end else if (rewind) begin
            rd_ptr_q <= '0;
        end else if (step_en) begin
            rd_ptr_q <= (rd_ptr_q == ADDR_WIDTH'(DEPTH - 1)) ? '0 : (rd_ptr_q + 1'b1);
        end
    end

    // Asynchronous Read Port for Zero-Latency Weight Delivery
    assign weight_out = mem[full_rd_addr];

    // Simulation-only guard: catch accidental writes into the active compute bank
    // synthesis translate_off
    always_ff @(posedge clk) begin
        if (rst_n && wr_en && step_en && (wr_buf_sel == rd_buf_sel)) begin
            $error("[%0t] %m: WEIGHT BANK COLLISION! Writing bank %0d while MXU is reading it.",
                   $time, wr_buf_sel);
        end
    end
    // synthesis translate_on

endmodule
`default_nettype wire