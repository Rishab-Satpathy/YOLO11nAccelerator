//------------------------------------------------------------------------------
// File       : sync_barrier.sv
// Module     : sync_barrier
// Project    : YOLO11n Custom INT8 Accelerator (V2.2 Token-Credit DAE)
// Description: Module 7 Credit-Based Decoupled Access/Execute Coordinator.
//              - Stage A (Access): DMA-Read runs independently off Queue A,
//                consuming empty_act_credits (init 2) and toggling Ping/Pong.
//              - Stage B (Execute+Drain): Compute + VPU + DMA-Write launch
//                together off Queue B/C once filled_act_credits > 0. As soon
//                as AGU + Scratchpad finish reading a bank, empty_act_credit
//                is immediately returned to DMA-Read for early prefetch while
//                VPU/DMA-Write finishes draining that tile cleanly.
//------------------------------------------------------------------------------

`timescale 1ns / 1ps
`default_nettype none

module sync_barrier (
    input  wire  clk,
    input  wire  rst,

    // Command Queue Status & Combinational Pop Controls (To/From Module 6)
    input  wire  rd_q_empty_in,
    output wire  rd_q_pop_out,

    input  wire  comp_q_empty_in,
    output wire  comp_q_pop_out,

    input  wire  wr_q_empty_in,
    output wire  wr_q_pop_out,

    // Datapath Completion & Drain Status
    input  wire  dma_rd_done_in,
    input  wire  agu_done_in,
    input  wire  sram_idle_in,
    input  wire  dma_wr_done_in,

    // Ping-Pong Scratchpad Ownership
    output logic compute_buf_sel_out,
    output logic dma_buf_sel_out,

    // Independent Engine Start Pulses
    output logic dma_rd_start_pulse_out,
    output logic comp_start_pulse_out,
    output logic dma_wr_start_pulse_out,

    // Global Activity & Completion Status
    output wire  engines_busy_out,
    output logic all_tiles_done_pulse_out
);

    // 2-bit credit counters for 2 scratchpad banks (Ping=0, Pong=1)
    logic [1:0] empty_act_credits_q;  // Init 2 (both Ping & Pong free)
    logic [1:0] filled_act_credits_q; // Init 0 (no banks filled yet)

    logic dma_rd_active_q;
    logic exec_active_q;
    logic agu_finished_q;
    logic comp_buf_done_q;

    assign engines_busy_out = dma_rd_active_q || exec_active_q;

    // Issue conditions
    wire can_start_rd   = !dma_rd_active_q && !rd_q_empty_in &&
                          (empty_act_credits_q > 2'd0);
    wire can_start_exec = !exec_active_q && !comp_q_empty_in && !wr_q_empty_in &&
                          (filled_act_credits_q > 2'd0);

    // Completion events
    wire rd_finishing      = dma_rd_active_q && dma_rd_done_in;
    wire comp_buf_released = exec_active_q && !comp_buf_done_q &&
                             (agu_finished_q || agu_done_in) && sram_idle_in;
    wire exec_finishing    = exec_active_q && dma_wr_done_in;

    // Combinational FIFO pops advance pointers on the exact completion edge
    assign rd_q_pop_out   = rd_finishing;
    assign comp_q_pop_out = exec_finishing;
    assign wr_q_pop_out   = exec_finishing;

    // Credit delta events
    wire dec_empty_cred  = can_start_rd;
    wire inc_empty_cred  = comp_buf_released;

    wire inc_filled_cred = rd_finishing;
    wire dec_filled_cred = can_start_exec;

    always_ff @(posedge clk) begin
        if (rst) begin
            empty_act_credits_q      <= 2'd2;
            filled_act_credits_q     <= 2'd0;
            dma_buf_sel_out          <= 1'b0;
            compute_buf_sel_out      <= 1'b0;
            dma_rd_active_q          <= 1'b0;
            exec_active_q            <= 1'b0;
            agu_finished_q           <= 1'b0;
            comp_buf_done_q          <= 1'b0;
            dma_rd_start_pulse_out   <= 1'b0;
            comp_start_pulse_out     <= 1'b0;
            dma_wr_start_pulse_out   <= 1'b0;
            all_tiles_done_pulse_out <= 1'b0;
        end else begin
            // Default 1-cycle strobes
            dma_rd_start_pulse_out   <= 1'b0;
            comp_start_pulse_out     <= 1'b0;
            dma_wr_start_pulse_out   <= 1'b0;
            all_tiles_done_pulse_out <= 1'b0;

            // 1. DMA-Read Engine (Independent Access Stage)
            if (can_start_rd) begin
                dma_rd_active_q        <= 1'b1;
                dma_rd_start_pulse_out <= 1'b1;
            end else if (rd_finishing) begin
                dma_rd_active_q <= 1'b0;
                dma_buf_sel_out <= ~dma_buf_sel_out; // Flip Ping <-> Pong
            end

            // 2. Compute + VPU + DMA-Write Stage (Execute & Drain)
            if (can_start_exec) begin
                exec_active_q          <= 1'b1;
                agu_finished_q         <= 1'b0;
                comp_buf_done_q        <= 1'b0;
                comp_start_pulse_out   <= 1'b1;
                dma_wr_start_pulse_out <= 1'b1;
            end else if (exec_active_q) begin
                if (agu_done_in) begin
                    agu_finished_q <= 1'b1;
                end
                if (comp_buf_released) begin
                    comp_buf_done_q     <= 1'b1;
                    compute_buf_sel_out <= ~compute_buf_sel_out; // Flip Ping <-> Pong
                end
                if (exec_finishing) begin
                    exec_active_q            <= 1'b0;
                    agu_finished_q           <= 1'b0;
                    comp_buf_done_q          <= 1'b0;
                    all_tiles_done_pulse_out <= 1'b1; // Dispatcher gates IRQ on queues empty
                end
            end

            // 3. Race-Safe Credit Counter Updates
            case ({inc_empty_cred, dec_empty_cred})
                2'b10:   empty_act_credits_q <= empty_act_credits_q + 2'd1;
                2'b01:   empty_act_credits_q <= empty_act_credits_q - 2'd1;
                default: empty_act_credits_q <= empty_act_credits_q;
            endcase

            case ({inc_filled_cred, dec_filled_cred})
                2'b10:   filled_act_credits_q <= filled_act_credits_q + 2'd1;
                2'b01:   filled_act_credits_q <= filled_act_credits_q - 2'd1;
                default: filled_act_credits_q <= filled_act_credits_q;
            endcase
        end
    end

endmodule
`default_nettype wire