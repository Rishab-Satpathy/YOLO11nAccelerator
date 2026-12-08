//------------------------------------------------------------------------------
// File       : cdc_utils.sv
// Project    : YOLO11n Custom INT8 Accelerator (V2.3 GALS Multi-Clock)
// Description: Reusable Clock-Domain Crossing (CDC) primitives:
//              1. cdc_pulse_sync : 2-phase toggle synchronizer for 1-cycle pulses
//              2. cdc_rst_sync   : Async-assert, sync-deassert reset bridge
//------------------------------------------------------------------------------

`timescale 1ns / 1ps
`default_nettype none

module cdc_pulse_sync (
    input  wire  src_clk,
    input  wire  src_rst,
    input  wire  src_pulse,

    input  wire  dst_clk,
    input  wire  dst_rst,
    output wire  dst_pulse
);
    logic src_tog_q;

    always_ff @(posedge src_clk) begin
        if (src_rst) begin
            src_tog_q <= 1'b0;
        end else if (src_pulse) begin
            src_tog_q <= ~src_tog_q;
        end
    end

    (* ASYNC_REG = "TRUE" *) logic dst_sync1_q;
    (* ASYNC_REG = "TRUE" *) logic dst_sync2_q;
    logic                          dst_sync3_q;

    always_ff @(posedge dst_clk) begin
        if (dst_rst) begin
            dst_sync1_q <= 1'b0;
            dst_sync2_q <= 1'b0;
            dst_sync3_q <= 1'b0;
        end else begin
            dst_sync1_q <= src_tog_q;
            dst_sync2_q <= dst_sync1_q;
            dst_sync3_q <= dst_sync2_q;
        end
    end

    assign dst_pulse = dst_sync2_q ^ dst_sync3_q;

endmodule

module cdc_rst_sync (
    input  wire  clk,
    input  wire  async_rst_in,
    output wire  sync_rst_out
);
    (* ASYNC_REG = "TRUE" *) logic [1:0] rst_sync_q;

    always_ff @(posedge clk or posedge async_rst_in) begin
        if (async_rst_in) begin
            rst_sync_q <= 2'b11;
        end else begin
            rst_sync_q <= {rst_sync_q[0], 1'b0};
        end
    end

    assign sync_rst_out = rst_sync_q[1];

endmodule
`default_nettype wire