//------------------------------------------------------------------------------
// File       : tb_yolo11n_accelerator_top.sv
// Description: V2.2 Multi-Tile Bit-Exact Co-Simulation Testbench for YOLO11n
//              INT8 Hardware Accelerator.
//              1. Preloads Ping (bank 0) weights and enqueues Tile 0.
//              2. Concurrently preloads Pong (bank 1) weights and enqueues
//                 Tile 1 while Tile 0 is still running (tests command queues).
//              3. Verifies true overlap: Tile 1 DMA-Read (Pong) overlaps
//                 Tile 0 Compute (Ping) via token credits.
//              4. Applies V1 chaos backpressure + 420-cycle stall burst.
//              5. Verifies all 32 output pixels (Tile 0 + Tile 1) bit-exact
//                 against golden_output.hex.
//------------------------------------------------------------------------------

`timescale 1ns / 1ps
`default_nettype none

module tb_yolo11n_accelerator_top;

    localparam int AXI_ADDR_WIDTH = 32;
    localparam int AXI_DATA_WIDTH = 64;
    localparam int NUM_COLS       = 8;
    localparam int WIN_TAPS       = 9;
    localparam int TOTAL_PIXELS   = 32; // 2 tiles x 16 output pixels each

    //==========================================================================
    // SECTION 1: Signals, Telemetry Probes & DUT Instantiation
    //==========================================================================
    logic clk;
    logic rst;
    logic sim_done;
    logic accel_irq;

    // AXI4-Lite Control Signals (From CPU Master)
    logic [AXI_ADDR_WIDTH-1:0] s_axi_awaddr;
    logic                      s_axi_awvalid;
    logic                      s_axi_awready;
    logic [31:0]               s_axi_wdata;
    logic [3:0]                s_axi_wstrb;
    logic                      s_axi_wvalid;
    logic                      s_axi_wready;
    logic [1:0]                s_axi_bresp;
    logic                      s_axi_bvalid;
    logic                      s_axi_bready;
    logic [AXI_ADDR_WIDTH-1:0] s_axi_araddr;
    logic                      s_axi_arvalid;
    logic                      s_axi_arready;
    logic [31:0]               s_axi_rdata;
    logic [1:0]                s_axi_rresp;
    logic                      s_axi_rvalid;
    logic                      s_axi_rready;

    // AXI4-HP Master Bus (To Simulated DDR3 Memory)
    logic [AXI_ADDR_WIDTH-1:0] m_axi_araddr;
    logic [7:0]                m_axi_arlen;
    logic [2:0]                m_axi_arsize;
    logic [1:0]                m_axi_arburst;
    logic                      m_axi_arvalid;
    logic                      m_axi_arready;
    logic [AXI_DATA_WIDTH-1:0] m_axi_rdata;
    logic [1:0]                m_axi_rresp;
    logic                      m_axi_rlast;
    logic                      m_axi_rvalid;
    logic                      m_axi_rready;

    logic [AXI_ADDR_WIDTH-1:0] m_axi_awaddr;
    logic [7:0]                m_axi_awlen;
    logic [2:0]                m_axi_awsize;
    logic [1:0]                m_axi_awburst;
    logic                      m_axi_awvalid;
    logic                      m_axi_awready;
    logic [AXI_DATA_WIDTH-1:0] m_axi_wdata;
    logic [7:0]                m_axi_wstrb;
    logic                      m_axi_wlast;
    logic                      m_axi_wvalid;
    logic                      m_axi_wready;
    logic [1:0]                m_axi_bresp;
    logic                      m_axi_bvalid;
    logic                      m_axi_bready;

    // Ping-Pong Weight Ring Buffer Preload Interface
    // (weight_rd_buf_sel is now driven internally per tile by Module 6!)
    logic [NUM_COLS-1:0]       weight_wr_en;
    logic                      weight_wr_buf_sel;
    logic [4:0]                weight_wr_addr;
    logic signed [17:0][7:0]   weight_wr_data;

    // Golden Output & Verification Counters
    logic [63:0] golden [0:15];
    int          ddr_wr_count;
    int          mism;
    int          check_errors;
    bit          saw_tile0_dst;
    bit          saw_tile1_dst;

    // Randomized Backpressure Controls
    int unsigned stall_pct;
    logic [31:0] rng;
    logic        ready_drv;
    int          burst_left;
    logic        rnd_w, rnd_r;
    logic        m_axi_rvalid_q;

    // V1 MXU / Result FIFO & V2.2 Overlap Telemetry Probes
    wire         vr         = dut.u_datapath.u_module2_mxu.vpu_ready_in;
    wire         mv         = dut.u_datapath.u_module2_mxu.mxu_valid_out;
    wire [255:0] md         = dut.u_datapath.u_module2_mxu.mxu_data_out;
    wire [4:0]   fifo_cnt   = dut.u_datapath.u_module2_mxu.u_res_fifo.count_q;
    wire         fifo_afull = dut.u_datapath.u_module2_mxu.u_res_fifo.almost_full;

    int           stall_cycles, hold_cycles, skid_cycles, accepted;
    int           max_fifo_cnt, afull_cycles;
    int           overlap_cycles;
    int           ping_comp_cycles, pong_comp_cycles;
    int           ping_w_cycles, pong_w_cycles;
    bit           long_stall_fired;
    logic         hold_q;
    logic [255:0] hold_data_q;

    // DUT Instantiation
    yolo11n_accelerator_top #(
        .AXI_ADDR_WIDTH (AXI_ADDR_WIDTH),
        .AXI_DATA_WIDTH (AXI_DATA_WIDTH),
        .NUM_COLS       (NUM_COLS),
        .WIN_TAPS       (WIN_TAPS)
    ) dut (.*);

    // 125 MHz Clock Generation (8.0 ns period)
    initial begin
        clk      = 1'b0;
        sim_done = 1'b0;
    end
    always #4.0 if (!sim_done) clk = ~clk;

    //==========================================================================
    // SECTION 2: Simulated DDR3 Memory Slave Model (Expanded for 2 Tiles)
    //==========================================================================
    logic [AXI_DATA_WIDTH-1:0] ddr3_input_ram  [0:4095];
    logic [AXI_DATA_WIDTH-1:0] ddr3_out_buffer [0:TOTAL_PIXELS-1];
    logic [7:0]                axi_rd_beats_left;
    logic                      axi_rd_active;
    logic [11:0]               axi_rd_idx;
    logic [5:0]                ddr_wr_idx;

    initial begin
        stall_pct = 25;
        if (!$value$plusargs("STALL=%d", stall_pct)) stall_pct = 25;
        rng = 32'hACE1ACE1;
        if (!$value$plusargs("SEED=%d", rng)) rng = 32'hACE1ACE1;
        ready_drv  = 1'b1;
        burst_left = 0;
        rnd_w      = 1'b1;
        rnd_r      = 1'b1;
        mism       = 0;
    end

    initial begin
        $readmemh("C:/Users/risha/OneDrive/Documents/mdmSirResearch/golden_output.hex", golden);
    end

    initial begin
        for (int i = 0; i < 4096; i++)         ddr3_input_ram[i]  = 64'd0;
        for (int i = 0; i < TOTAL_PIXELS; i++) ddr3_out_buffer[i] = 64'd0;
        $readmemh("C:/Users/risha/OneDrive/Documents/mdmSirResearch/input_image.hex", ddr3_input_ram);
    end

    assign m_axi_arready = !axi_rd_active;
    assign m_axi_rresp   = 2'b00;
    assign m_axi_rdata   = ddr3_input_ram[axi_rd_idx];
    assign m_axi_rvalid  = axi_rd_active && m_axi_rvalid_q;
    assign m_axi_rlast   = axi_rd_active && (axi_rd_beats_left == 8'd0);

    assign m_axi_awready = 1'b1;
    assign m_axi_wready  = rnd_w;
    assign m_axi_bresp   = 2'b00;

    // AXI R-channel valid generator (holds RVALID steady once asserted)
    always_ff @(posedge clk) begin
        if (rst) begin
            m_axi_rvalid_q <= 1'b0;
        end else if (!axi_rd_active) begin
            m_axi_rvalid_q <= 1'b0;
        end else if (m_axi_rvalid_q && !m_axi_rready) begin
            m_axi_rvalid_q <= 1'b1;
        end else begin
            m_axi_rvalid_q <= rnd_r;
        end
    end

    always_ff @(posedge clk) begin
        if (rst) begin
            axi_rd_active     <= 1'b0;
            axi_rd_beats_left <= 8'd0;
            axi_rd_idx        <= 12'd0;
            m_axi_bvalid      <= 1'b0;
            ddr_wr_idx        <= 6'd0;
            ddr_wr_count      <= 0;
            saw_tile0_dst     <= 1'b0;
            saw_tile1_dst     <= 1'b0;
        end else begin
            // AXI Read Engine
            if (!axi_rd_active) begin
                if (m_axi_arvalid && m_axi_arready) begin
                    axi_rd_active     <= 1'b1;
                    axi_rd_beats_left <= m_axi_arlen;
                    axi_rd_idx        <= m_axi_araddr[14:3];
                end
            end else if (m_axi_rvalid && m_axi_rready) begin
                axi_rd_idx <= axi_rd_idx + 12'd1;
                if (axi_rd_beats_left == 8'd0) begin
                    axi_rd_active <= 1'b0;
                end else begin
                    axi_rd_beats_left <= axi_rd_beats_left - 8'd1;
                end
            end

            // Track AXI AW destination addresses for Tile 0 & Tile 1
            if (m_axi_awvalid && m_axi_awready) begin
                if (m_axi_awaddr == 32'h2000_0000) saw_tile0_dst <= 1'b1;
                if (m_axi_awaddr == 32'h2000_0080) saw_tile1_dst <= 1'b1;
            end

            // AXI Write Engine (Captures all 32 quantized INT8 outputs)
            if (m_axi_wvalid && m_axi_wready) begin
                if (ddr_wr_idx < TOTAL_PIXELS) begin
                    ddr3_out_buffer[ddr_wr_idx] <= m_axi_wdata;
                end
                $display("[TIME %0t ns] [DDR3 WR] Pixel %02d (Tile %0d) | Data=%016h",
                    $time, ddr_wr_idx, (ddr_wr_idx >= 16) ? 1 : 0, m_axi_wdata);
                ddr_wr_idx   <= ddr_wr_idx + 6'd1;
                ddr_wr_count <= ddr_wr_count + 1;
                m_axi_bvalid <= 1'b1;
            end else if (m_axi_bvalid && m_axi_bready) begin
                m_axi_bvalid <= 1'b0;
            end
        end
    end

    // AXI-Lite Single Master Write Task
    task automatic cpu_axi_lite_write(input logic [31:0] addr, input logic [31:0] data);
        begin
            @(posedge clk);
            s_axi_awaddr  <= addr;
            s_axi_awvalid <= 1'b1;
            s_axi_wdata   <= data;
            s_axi_wstrb   <= 4'hF;
            s_axi_wvalid  <= 1'b1;
            s_axi_bready  <= 1'b1;

            wait (s_axi_awready && s_axi_wready);
            @(posedge clk);
            s_axi_awvalid <= 1'b0;
            s_axi_wvalid  <= 1'b0;

            wait (s_axi_bvalid);
            @(posedge clk);
            s_axi_bready  <= 1'b0;
        end
    endtask

    // Weight File Storage Array
    logic [143:0] weight_file_mem [0:255];
    initial begin
        for (int i = 0; i < 256; i++) weight_file_mem[i] = 144'd0;
        $readmemh("C:/Users/risha/OneDrive/Documents/mdmSirResearch/weights_layer.hex", weight_file_mem);
    end

    //==========================================================================
    // SECTION 3: Main Stimulus Orchestrator (2-Tile Overlapped Execution)
    //==========================================================================
    initial begin
        rst               = 1'b1;
        s_axi_awaddr      = '0;
        s_axi_awvalid     = 1'b0;
        s_axi_wdata       = '0;
        s_axi_wstrb       = '0;
        s_axi_wvalid      = 1'b0;
        s_axi_bready      = 1'b0;
        s_axi_araddr      = '0;
        s_axi_arvalid     = 1'b0;
        s_axi_rready      = 1'b0;
        weight_wr_en      = '0;
        weight_wr_buf_sel = 1'b0;
        weight_wr_addr    = '0;
        weight_wr_data    = '0;

        #40;
        @(posedge clk);
        rst = 1'b0;
        @(posedge clk);

        // Step 1: Preload real weights into Ping Weight Bank (0) for Tile 0
        $display("[TIME %0t ns] Preloading Weights into Ping Bank (0)...", $time);
        for (int c = 0; c < NUM_COLS; c++) begin
            for (int addr = 0; addr < 32; addr++) begin
                @(posedge clk);
                weight_wr_buf_sel <= 1'b0;
                weight_wr_en      <= (1'b1 << c);
                weight_wr_addr    <= addr[4:0];
                weight_wr_data    <= weight_file_mem[c * 32 + addr];
            end
        end
        @(posedge clk);
        weight_wr_en <= '0;

        // Step 2: CPU writes Tile 0 Descriptors & Enqueues Tile 0 (Weight Bank 0)
        $display("[TIME %0t ns] [V2.2] Enqueuing Tile 0 (dst=0x2000_0000, w_bank=0)...", $time);
        cpu_axi_lite_write(32'h10, 32'h1000_0000); // SRC ADDR
        cpu_axi_lite_write(32'h14, 32'h2000_0000); // DST ADDR (Tile 0)
        cpu_axi_lite_write(32'h18, 32'd4096);      // BEATS = 4096
        cpu_axi_lite_write(32'h20, 32'h0008_0008); // W_in=8, H_in=8
        cpu_axi_lite_write(32'h24, 32'h0004_0004); // W_out=4, H_out=4
        cpu_axi_lite_write(32'h28, 32'h0000_6040); // Pad=1, Stride=2, Cin=64
        cpu_axi_lite_write(32'h30, 32'h0006_0001); // ZP=0, Shift=6, Mult=1
        for (int c = 0; c < 8; c++) begin
            cpu_axi_lite_write(32'h40 + (c * 4), 32'sd0);
        end
        cpu_axi_lite_write(32'h00, 32'h0000_0001); // [0]=1 Enqueue, [2]=0 Ping weights

        // Step 3: While Tile 0 DMA-Read is ALREADY running in hardware,
        // preload Pong Weight Bank (1) and enqueue Tile 1 WITHOUT waiting!
        $display("[TIME %0t ns] [V2.2] Preloading Pong Weights (1) while Tile 0 runs...", $time);
        for (int c = 0; c < NUM_COLS; c++) begin
            for (int addr = 0; addr < 32; addr++) begin
                @(posedge clk);
                weight_wr_buf_sel <= 1'b1;
                weight_wr_en      <= (1'b1 << c);
                weight_wr_addr    <= addr[4:0];
                weight_wr_data    <= weight_file_mem[c * 32 + addr];
            end
        end
        @(posedge clk);
        weight_wr_en      <= '0;
        weight_wr_buf_sel <= 1'b0;

        $display("[TIME %0t ns] [V2.2] Enqueuing Tile 1 (dst=0x2000_0080, w_bank=1)...", $time);
        cpu_axi_lite_write(32'h14, 32'h2000_0080); // DST ADDR (Tile 1)
        cpu_axi_lite_write(32'h00, 32'h0000_0005); // [0]=1 Enqueue, [2]=1 Pong weights

        // Step 4: Wait for single completion IRQ after BOTH tiles drain
        wait (accel_irq == 1'b1);
        $display("[TIME %0t ns] >> ALL-TILES INTERRUPT (accel_irq) RECEIVED!", $time);
        repeat (10) @(posedge clk);

        // Step 5: Bit-Exact Verification across ALL 32 Pixels (Tile 0 + Tile 1)
        @(negedge clk);
        mism = 0;
        for (int p = 0; p < TOTAL_PIXELS; p++) begin
            if ($isunknown(golden[p % 16]) || (ddr3_out_buffer[p] !== golden[p % 16])) begin
                mism++;
                $display("MISMATCH px%02d (Tile %0d) hw=%016h gold=%016h",
                         p, (p >= 16) ? 1 : 0, ddr3_out_buffer[p], golden[p % 16]);
            end
        end

        $display("\n=======================================================");
        $display("     V2.2 TWO-TILE OVERLAPPED EXECUTION SUMMARY        ");
        $display("=======================================================");
        $display("  DDR3 Pixels Written : %0d / %0d (mism=%0d, errors=%0d)",
                 ddr_wr_count, TOTAL_PIXELS, mism, check_errors);
        $display("  V1 Elastic Stats    : stall=%0d hold=%0d skid=%0d accepted=%0d",
                 stall_cycles, hold_cycles, skid_cycles, accepted);
        $display("  V1 Result FIFO      : max_depth=%0d/16 almost_full_cycles=%0d",
                 max_fifo_cnt, afull_cycles);
        $display("  V2.2 Overlap Cycles : %0d (Tile 1 DMA-Rd || Tile 0 Compute)",
                 overlap_cycles);
        $display("  V2.2 Act Banks Used : Ping=%0d cyc | Pong=%0d cyc",
                 ping_comp_cycles, pong_comp_cycles);
        $display("  V2.2 Wgt Banks Used : Ping=%0d cyc | Pong=%0d cyc",
                 ping_w_cycles, pong_w_cycles);
        $display("  V2.2 Dst Addrs Seen : Tile0(0x20000000)=%b | Tile1(0x20000080)=%b",
                 saw_tile0_dst, saw_tile1_dst);
        $display("=======================================================\n");

        if (mism == 0 && accepted == TOTAL_PIXELS && ddr_wr_count == TOTAL_PIXELS &&
            stall_cycles > 0 && hold_cycles > 0 && skid_cycles > 0 &&
            overlap_cycles > 0 && ping_comp_cycles > 0 && pong_comp_cycles > 0 &&
            ping_w_cycles > 0 && pong_w_cycles > 0 &&
            saw_tile0_dst && saw_tile1_dst && check_errors == 0) begin
            $display("TB_PASS");
        end else begin
            $display("TB_FAIL");
        end

        sim_done = 1'b1;
        $finish;
    end

    //==========================================================================
    // SECTION 4: Chaos Backpressure Driver, Monitors & Watchdog
    //==========================================================================
    initial force dut.u_datapath.ext_vpu_stall_n = ready_drv;

    always @(negedge clk) begin
        rng = rng ^ (rng << 13);
        rng = rng ^ (rng >> 17);
        rng = rng ^ (rng << 5);

        if (rst) begin
            ready_drv        = 1'b1;
            rnd_w            = 1'b1;
            rnd_r            = 1'b1;
            burst_left       = 0;
            long_stall_fired = 1'b0;
        end else if (stall_pct == 0) begin
            ready_drv = 1'b1;
            rnd_w     = 1'b1;
            rnd_r     = 1'b1;
        end else begin
            if (!long_stall_fired && mv) begin
                long_stall_fired = 1'b1;
                ready_drv        = 1'b0;
                burst_left       = 420;
            end else if (burst_left > 0) begin
                ready_drv = 1'b0;
                burst_left--;
            end else if (rng[31:28] == 0) begin
                ready_drv  = 1'b0;
                burst_left = 6 + rng[2:0];
            end else begin
                ready_drv = ((rng[23:16] % 100) >= stall_pct);
            end

            rnd_w = ((rng[7:0]  % 100) >= stall_pct);
            rnd_r = ((rng[15:8] % 100) >= stall_pct);
        end
    end

    always @(posedge clk) begin
        if (rst) begin
            stall_cycles     <= 0;
            hold_cycles      <= 0;
            skid_cycles      <= 0;
            accepted         <= 0;
            check_errors     <= 0;
            max_fifo_cnt     <= 0;
            afull_cycles     <= 0;
            overlap_cycles   <= 0;
            ping_comp_cycles <= 0;
            pong_comp_cycles <= 0;
            ping_w_cycles    <= 0;
            pong_w_cycles    <= 0;
            hold_q           <= 1'b0;
            hold_data_q      <= '0;
        end else begin
            if (!vr)
                stall_cycles <= stall_cycles + 1;

            if (mv && !vr) begin
                hold_cycles <= hold_cycles + 1;
                if (!hold_q)
                    hold_data_q <= md;
            end

            if (mv && vr)
                accepted <= accepted + 1;

            if (dut.u_datapath.u_module3_sram.skid_valid_q)
                skid_cycles <= skid_cycles + 1;

            if (int'(fifo_cnt) > max_fifo_cnt)
                max_fifo_cnt <= int'(fifo_cnt);

            if (fifo_afull)
                afull_cycles <= afull_cycles + 1;

            // V2.2 Concurrency & Ping-Pong Coverage Counters
            if (dut.dma_rd_busy && dut.comp_busy)
                overlap_cycles <= overlap_cycles + 1;

            if (dut.u_datapath.u_module2_mxu.step_active) begin
                if (dut.compute_buf_sel == 1'b0) ping_comp_cycles <= ping_comp_cycles + 1;
                else                             pong_comp_cycles <= pong_comp_cycles + 1;

                if (dut.cfg_weight_buf_sel == 1'b0) ping_w_cycles <= ping_w_cycles + 1;
                else                                pong_w_cycles <= pong_w_cycles + 1;
            end

            if (hold_q && !(mv && (md === hold_data_q))) begin
                check_errors <= check_errors + 1;
                $error("[CHECK] MXU result changed or dropped during stall");
            end

            hold_q <= mv && !vr;
        end
    end

    // Watchdog timeout (2 ms)
    initial begin
        #2_000_000;
        if (!sim_done)
            $fatal(1, "TB_FAIL: timeout (possible dropped beat or deadlock)");
    end

endmodule
`default_nettype wire