//------------------------------------------------------------------------------
// File       : mxu_result_fifo.sv
// Module     : mxu_result_fifo
// Project    : YOLO11n Custom INT8 Accelerator (V1 Elastic Pipeline)
// Description: Synchronous First-Word Fall-Through (FWFT) Distributed-RAM FIFO
//              with programmable almost_full headroom for stall-free pipeline
//              draining. Maps cleanly to Xilinx RAM32M LUTRAM primitives.
//------------------------------------------------------------------------------

`timescale 1ns / 1ps
`default_nettype none

module mxu_result_fifo #(
    parameter int DATA_WIDTH         = 256, // 8 columns x 32-bit INT32
    parameter int DEPTH              = 16,  // Must be power of 2 (maps to RAM32M)
    parameter int ALMOST_FULL_THRESH = 11   // Leaves 5 slots >= 4-stage PE drain
)(
    input  wire                   clk,
    input  wire                   rst_n,

    // Write Interface (from MXU Stage 4 - must never overflow due to headroom)
    input  wire                   wr_valid,
    input  wire  [DATA_WIDTH-1:0] wr_data,
    output wire                   almost_full,
    output wire                   full,

    // Read Interface (FWFT Valid/Ready to VPU)
    output wire                   rd_valid,
    input  wire                   rd_ready,
    output wire  [DATA_WIDTH-1:0] rd_data,
    output wire                   empty
);

    localparam int ADDR_WIDTH  = $clog2(DEPTH);
    localparam int COUNT_WIDTH = $clog2(DEPTH + 1);

    // Distributed RAM storage (no reset so Vivado infers RAM32M LUTRAM)
    (* ram_style = "distributed" *)
    logic [DATA_WIDTH-1:0] mem [0:DEPTH-1];

    logic [ADDR_WIDTH-1:0]  wr_ptr_q;
    logic [ADDR_WIDTH-1:0]  rd_ptr_q;
    logic [COUNT_WIDTH-1:0] count_q;

    assign empty       = (count_q == '0);
    assign full        = (count_q == DEPTH[COUNT_WIDTH-1:0]);
    assign almost_full = (count_q >= ALMOST_FULL_THRESH[COUNT_WIDTH-1:0]);

    // FWFT output: head entry is always presented combinationally when !empty
    assign rd_valid    = !empty;
    assign rd_data     = mem[rd_ptr_q];

    wire do_push = wr_valid && !full;
    wire do_pop  = rd_valid && rd_ready;

    // Synchronous write port
    always_ff @(posedge clk) begin
        if (do_push) begin
            mem[wr_ptr_q] <= wr_data;
        end
    end

    // Pointer and occupancy tracking
    always_ff @(posedge clk) begin
        if (!rst_n) begin
            wr_ptr_q <= '0;
            rd_ptr_q <= '0;
            count_q  <= '0;
        end else begin
            if (do_push) begin
                wr_ptr_q <= wr_ptr_q + 1'b1;
            end
            if (do_pop) begin
                rd_ptr_q <= rd_ptr_q + 1'b1;
            end

            case ({do_push, do_pop})
                2'b10:   count_q <= count_q + 1'b1;
                2'b01:   count_q <= count_q - 1'b1;
                default: count_q <= count_q;
            endcase
        end
    end

    // Simulation-only overflow guard to catch any headroom misconfiguration
    // synthesis translate_off
    always_ff @(posedge clk) begin
        if (rst_n && wr_valid && full) begin
            $error("[%0t] %m: FIFO OVERFLOW! Increase DEPTH or lower ALMOST_FULL_THRESH.", $time);
        end
    end
    // synthesis translate_on

endmodule
`default_nettype wire 