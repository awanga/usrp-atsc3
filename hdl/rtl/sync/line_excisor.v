// SPDX-License-Identifier: CERN-OHL-W-2.0
// SPDX-FileCopyrightText: 2026 Alfred Wanga
//
// line_excisor.v — narrowband line removal ahead of bootstrap detection
//
// Bit-exact port of lib/sync/line_excisor.cc's ATSC3_FIXED_POINT path
// (see that header for the method). Per input sample:
//
//   out = saturate16(ring[s] - acc[s]); acc[s] = 0; ring[s] = in;
//
// with s = count mod N: ring holds the last N inputs and acc the lines
// already found in them. Every N/2 inputs (a hop) the input stalls while
// one frame is processed:
//
//   1. Analysis: the last N inputs, oldest first, times the Hann window
//      (round_shift15), conjugated, through a normalized inverse FFT,
//      conjugated again: X = FFT(w x) / N in natural bin order.
//   2. Per bin: avg += (|X|^2 - avg + 8) >>> 4.
//   3. Marking, up to MAX_PASSES passes: over the bins not yet marked,
//      sum = sum of avg and count; a bin is a line when
//      avg * count * 16 > threshold_q4 * sum; each line marks itself and
//      GUARD bins either side (mod N). A pass with no line ends marking.
//   4. Resynthesis: the first MAX_EXCISED marked bins (index order) of X,
//      all others zero, through an unnormalized inverse FFT; the result
//      is added into acc for the frame's N slots.
//
// Marks carry the pass that set them (1..MAX_PASSES, 0 = unmarked), so
// guard bins can be written as soon as a line is found: bins marked in
// the current pass still count as unmarked for the rest of its scan, as
// they do in the C++, where marks are applied after the scan. A guard
// write never overwrites an earlier pass's mark.
//
// Bounds: |X|^2 <= 2 * 32767^2 < 2^31, so avg (which never exceeds the
// largest power it has seen, nor drops below 0) fits 32 bits unsigned;
// sum < 2^42; both sides of the line test < 2^59. acc[s] receives the
// lines of exactly two frames before it is read and cleared, each
// saturated to +-32767, so 18 bits per rail hold it exactly.
//
// The two inverse FFTs are fft_engine.v instances (2^N_LOG2 points,
// natural order), one normalized and one not: fft_engine.v fixes
// normalization per instance. One shared 44 x 18 signed multiplier serves
// the window, the bin powers and the line tests. Sequential, correctness
// first: per hop of 1024 inputs roughly 6k cycles of per-sample work,
// 50k for the analysis, 6k-40k for marking and, when lines were found,
// 55k for resynthesis -- about 60 to 150 cycles per input against 16.3
// available at 100 MHz and 6.144 MS/s. One shared FFT and a pipelined
// datapath are area/throughput work for later.
//
// AXI4-S: TDATA=ci16 {re[15:0], im[15:0]} in and out, one output per
// input (the first N outputs are the zero-history's), TLAST in ignored and
// out always 0. A computed output is held until accepted; input is not
// accepted while an output is pending or a frame is being processed.
//
// Monitor: after each frame's marking, mon_valid pulses with mon_excised
// (get_last_excised_bins()) and mon_capped (the frame hit the
// MAX_EXCISED cap; get_capped_frames() counts these).
//
// cfg_threshold_q4 (threshold x 16) is validated and latched at reset:
// the C++ requires threshold > 1, so a value <= 16 raises
// cfg_threshold_invalid and the default 256 (threshold 16) is used.
// After reset the ring, acc and average RAMs are cleared (N cycles, the
// C++ reset()) before s_axis_tready rises.

`include "axi4s_types.vh"

module line_excisor #(
    parameter N_LOG2      = 11,  // frame length N = 2048
    parameter MAX_PASSES  = 4,
    parameter MAX_EXCISED = 128,
    // $readmemh images: the Hann window (line_excisor_window_gen) and the
    // forward twiddles of an N-point transform (fft_twiddle_gen N). Pass
    // absolute paths in tools that resolve them from their own directory.
    parameter WINDOW_HEX  = "line_excisor_window.hex",
    parameter TWIDDLE_HEX = "fft_twiddles_2k.hex"
) (
    input  wire        clk,
    input  wire        rst,  // synchronous, active-high

    input  wire [15:0] cfg_threshold_q4,
    output reg         cfg_threshold_invalid,

    `AXI4S_SLAVE(s_axis, `ATSC3_SAMPLE_WIDTH),
    `AXI4S_MASTER(m_axis, `ATSC3_SAMPLE_WIDTH),

    output reg         mon_valid,
    output reg  [7:0]  mon_excised,
    output reg         mon_capped
);

    localparam N    = 1 << N_LOG2;
    localparam AW   = N_LOG2;
    localparam GUARD = 2;
    localparam [15:0] DEFAULT_THRESHOLD_Q4 = 16'd256;
    localparam [AW-1:0] LAST = N - 1;
    localparam [AW-1:0] GUARD_A = GUARD;
    localparam [AW:0]   MAX_EXC = MAX_EXCISED[AW:0];

    localparam [4:0] ST_CLEAR   = 5'd0,
                     ST_IDLE    = 5'd1,
                     ST_OUT     = 5'd2,
                     ST_EMIT    = 5'd3,
                     ST_A_FEED  = 5'd4,
                     ST_A_RECV  = 5'd5,
                     ST_M_SUM   = 5'd6,
                     ST_M_K     = 5'd7,
                     ST_M_SCAN  = 5'd8,
                     ST_M_GUARD = 5'd9,
                     ST_M_DONE  = 5'd10,
                     ST_S_FEED  = 5'd11,
                     ST_S_RECV  = 5'd12;

    reg [4:0] state;
    reg [2:0] step;

    reg [15:0] threshold_q4;

    //--------------------------------------------------------------------
    // Memories: registered reads, one address per RAM per cycle
    //--------------------------------------------------------------------

    reg [31:0] ring_mem [0:N-1];  // {re, im}
    reg [35:0] acc_mem  [0:N-1];  // {re[17:0], im[17:0]}
    reg [31:0] bins_mem [0:N-1];  // {re, im}, conjugated analysis output
    reg [31:0] avg_mem  [0:N-1];
    reg [2:0]  mark_mem [0:N-1];  // pass that marked the bin, 0 = none
    reg [15:0] win_rom  [0:N-1];
`ifndef FORMAL_SKIP_ROM_INIT
    initial $readmemh(WINDOW_HEX, win_rom);
`endif

    reg [AW-1:0] ring_addr, acc_addr, bins_addr, avg_addr, mark_addr, win_addr;
    reg          ring_we, acc_we, bins_we, avg_we, mark_we;
    reg [31:0]   ring_wd, bins_wd, avg_wd;
    reg [35:0]   acc_wd;
    reg [2:0]    mark_wd;
    reg [31:0]   ring_q, bins_q, avg_q;
    reg [35:0]   acc_q;
    reg [2:0]    mark_q;
    reg [15:0]   win_q;

    always @(posedge clk) begin
        if (ring_we) ring_mem[ring_addr] <= ring_wd;
        if (acc_we)  acc_mem[acc_addr]   <= acc_wd;
        if (bins_we) bins_mem[bins_addr] <= bins_wd;
        if (avg_we)  avg_mem[avg_addr]   <= avg_wd;
        if (mark_we) mark_mem[mark_addr] <= mark_wd;
        ring_q <= ring_mem[ring_addr];
        acc_q  <= acc_mem[acc_addr];
        bins_q <= bins_mem[bins_addr];
        avg_q  <= avg_mem[avg_addr];
        mark_q <= mark_mem[mark_addr];
        win_q  <= win_rom[win_addr];
    end

    //--------------------------------------------------------------------
    // Shared multiplier
    //--------------------------------------------------------------------

    reg  signed [43:0] mul_a;
    reg  signed [17:0] mul_b;
    wire signed [61:0] mul_p = mul_a * mul_b;
    wire signed [63:0] mul_p64 = {{2{mul_p[61]}}, mul_p};

    function signed [43:0] op_a16;
        input signed [15:0] v;
        begin
            op_a16 = {{28{v[15]}}, v};
        end
    endfunction

    function signed [17:0] op_b16;
        input signed [15:0] v;
        begin
            op_b16 = {{2{v[15]}}, v};
        end
    endfunction

    function signed [15:0] sat16;
        input signed [63:0] v;
        begin
            if (v > 64'sd32767)
                sat16 = 16'sd32767;
            else if (v < -64'sd32767)
                sat16 = -16'sd32767;
            else
                sat16 = v[15:0];
        end
    endfunction

    // round_shift15(): (v + 2^14) >> 15, then the C++'s int16 cast.
    wire signed [63:0] rnd15 = (mul_p64 + 64'sd16384) >>> 15;

    //--------------------------------------------------------------------
    // FFT instances
    //--------------------------------------------------------------------

    reg  [31:0] fa_in_data, fs_in_data;
    reg         fa_in_valid, fs_in_valid;
    wire        fa_in_ready, fs_in_ready;
    wire [31:0] fa_out_data, fs_out_data;
    wire        fa_out_valid, fs_out_valid, fa_out_last, fs_out_last;
    reg         fa_out_ready, fs_out_ready;
    wire        fa_size_invalid, fs_size_invalid;
    wire [17:0] fft_size = 18'd1 << N_LOG2;

    fft_engine #(
        .TWIDDLE_HEX (TWIDDLE_HEX),
        .MIN_LOG2    (N_LOG2),
        .MAX_LOG2    (N_LOG2),
        .INVERSE     (1),
        .NORMALIZE   (1),
        .DC_CENTER   (0)
    ) u_fft_analysis (
        .clk                  (clk),
        .rst                  (rst),
        .cfg_fft_size         (fft_size),
        .cfg_fft_size_invalid (fa_size_invalid),
        .s_axis_tdata         (fa_in_data),
        .s_axis_tvalid        (fa_in_valid),
        .s_axis_tready        (fa_in_ready),
        .s_axis_tlast         (1'b0),
        .m_axis_tdata         (fa_out_data),
        .m_axis_tvalid        (fa_out_valid),
        .m_axis_tready        (fa_out_ready),
        .m_axis_tlast         (fa_out_last)
    );

    fft_engine #(
        .TWIDDLE_HEX (TWIDDLE_HEX),
        .MIN_LOG2    (N_LOG2),
        .MAX_LOG2    (N_LOG2),
        .INVERSE     (1),
        .NORMALIZE   (0),
        .DC_CENTER   (0)
    ) u_fft_synthesis (
        .clk                  (clk),
        .rst                  (rst),
        .cfg_fft_size         (fft_size),
        .cfg_fft_size_invalid (fs_size_invalid),
        .s_axis_tdata         (fs_in_data),
        .s_axis_tvalid        (fs_in_valid),
        .s_axis_tready        (fs_in_ready),
        .s_axis_tlast         (1'b0),
        .m_axis_tdata         (fs_out_data),
        .m_axis_tvalid        (fs_out_valid),
        .m_axis_tready        (fs_out_ready),
        .m_axis_tlast         (fs_out_last)
    );

    //--------------------------------------------------------------------
    // Datapath state
    //--------------------------------------------------------------------

    reg [AW-1:0]      pos;    // count mod N: the slot of the next input
    reg [AW-1:0]      first;  // oldest slot of the frame being processed
    reg [AW-1:0]      k;      // bin / frame index
    reg signed [15:0] x_re, x_im;
    reg signed [15:0] xw_re;
    reg signed [15:0] b_re, b_im;   // conjugated analysis bin
    reg signed [63:0] power;
    reg [43:0]        sum;          // < 2^42
    reg [AW:0]        count;        // unmarked bins, <= N
    reg signed [63:0] k_lim;        // threshold_q4 * sum
    reg [2:0]         pass;         // 0..MAX_PASSES-1
    reg [AW:0]        hits;
    reg [AW:0]        marked;       // bins marked this frame
    reg [2:0]         g;            // guard offset index, 0..2*GUARD
    reg [AW:0]        selected;     // marked bins sent to resynthesis

    wire signed [15:0] ring_re = ring_q[31:16];
    wire signed [15:0] ring_im = ring_q[15:0];
    wire signed [17:0] acc_re  = acc_q[35:18];
    wire signed [17:0] acc_im  = acc_q[17:0];

    wire signed [63:0] avg_s     = {32'd0, avg_q};
    wire signed [63:0] avg_next  = avg_s + ((power - avg_s + 64'sd8) >>> 4);
    wire signed [63:0] line_lhs  = mul_p64;  // avg * count * 16
    wire               eligible  = (mark_q == 3'd0) || (mark_q == pass + 3'd1);
    wire [AW:0]        excised   = (marked > MAX_EXC) ? MAX_EXC : marked;
    wire [15:0]        excised16 = {{(15-AW){1'b0}}, excised};  // MAX_EXCISED < 256
    wire [AW-1:0]      guard_idx = k - GUARD_A + {{(AW-3){1'b0}}, g};

    wire signed [15:0] fs_re = fs_out_data[31:16];
    wire signed [15:0] fs_im = fs_out_data[15:0];

    //--------------------------------------------------------------------
    // Control
    //--------------------------------------------------------------------

    always @(posedge clk) begin
        if (rst) begin
            cfg_threshold_invalid <= (cfg_threshold_q4 <= 16'd16);
            threshold_q4  <= (cfg_threshold_q4 <= 16'd16) ? DEFAULT_THRESHOLD_Q4
                                                           : cfg_threshold_q4;
            state         <= ST_CLEAR;
            step          <= 3'd0;
            pos           <= {AW{1'b0}};
            first         <= {AW{1'b0}};
            k             <= {AW{1'b0}};
            ring_addr <= {AW{1'b0}}; acc_addr <= {AW{1'b0}}; bins_addr <= {AW{1'b0}};
            avg_addr  <= {AW{1'b0}}; mark_addr <= {AW{1'b0}}; win_addr <= {AW{1'b0}};
            ring_we <= 1'b0; acc_we <= 1'b0; bins_we <= 1'b0; avg_we <= 1'b0; mark_we <= 1'b0;
            ring_wd <= 32'd0; acc_wd <= 36'd0; bins_wd <= 32'd0; avg_wd <= 32'd0;
            mark_wd <= 3'd0;
            mul_a <= 44'sd0;
            mul_b <= 18'sd0;
            x_re <= 16'sd0; x_im <= 16'sd0; xw_re <= 16'sd0;
            b_re <= 16'sd0; b_im <= 16'sd0;
            power    <= 64'sd0;
            sum      <= 44'd0;
            count    <= {(AW+1){1'b0}};
            k_lim    <= 64'sd0;
            pass     <= 3'd0;
            hits     <= {(AW+1){1'b0}};
            marked   <= {(AW+1){1'b0}};
            g        <= 3'd0;
            selected <= {(AW+1){1'b0}};
            fa_in_data <= 32'd0; fa_in_valid <= 1'b0; fa_out_ready <= 1'b0;
            fs_in_data <= 32'd0; fs_in_valid <= 1'b0; fs_out_ready <= 1'b0;
            s_axis_tready <= 1'b0;
            m_axis_tvalid <= 1'b0;
            m_axis_tdata  <= {`ATSC3_SAMPLE_WIDTH{1'b0}};
            m_axis_tlast  <= 1'b0;
            mon_valid   <= 1'b0;
            mon_excised <= 8'd0;
            mon_capped  <= 1'b0;
        end else begin
            ring_we   <= 1'b0;
            acc_we    <= 1'b0;
            bins_we   <= 1'b0;
            avg_we    <= 1'b0;
            mark_we   <= 1'b0;
            mon_valid <= 1'b0;

            case (state)
                // reset(): zero ring, acc and average, one slot a cycle.
                ST_CLEAR: begin
                    ring_we   <= 1'b1;  ring_wd <= 32'd0;  ring_addr <= k;
                    acc_we    <= 1'b1;  acc_wd  <= 36'd0;  acc_addr  <= k;
                    avg_we    <= 1'b1;  avg_wd  <= 32'd0;  avg_addr  <= k;
                    k <= k + 1'b1;
                    if (k == LAST) begin
                        state <= ST_IDLE;
                    end
                end

                ST_IDLE: begin
                    s_axis_tready <= 1'b1;
                    ring_addr     <= pos;
                    acc_addr      <= pos;
                    if (`AXI4S_FIRE(s_axis)) begin
                        s_axis_tready <= 1'b0;
                        x_re  <= s_axis_tdata[31:16];
                        x_im  <= s_axis_tdata[15:0];
                        step  <= 3'd0;
                        state <= ST_OUT;
                    end
                end

                // ring/acc at pos were addressed in ST_IDLE; one wait cycle,
                // then the output, the clear and the new input.
                ST_OUT: begin
                    if (step == 3'd0) begin
                        step <= 3'd1;
                    end else begin
                        m_axis_tdata  <= {sat16($signed({{48{ring_re[15]}}, ring_re}) -
                                                 $signed({{46{acc_re[17]}}, acc_re})),
                                          sat16($signed({{48{ring_im[15]}}, ring_im}) -
                                                 $signed({{46{acc_im[17]}}, acc_im}))};
                        m_axis_tvalid <= 1'b1;
                        ring_we <= 1'b1;  ring_wd <= {x_re, x_im};
                        acc_we  <= 1'b1;  acc_wd  <= 36'd0;
                        pos     <= pos + 1'b1;
                        step    <= 3'd0;
                        state   <= ST_EMIT;
                    end
                end

                ST_EMIT: begin
                    if (m_axis_tready) begin
                        m_axis_tvalid <= 1'b0;
                        if (pos[AW-2:0] == {(AW-1){1'b0}}) begin
                            // A hop: the frame is the last N inputs.
                            first  <= pos;
                            k      <= {AW{1'b0}};
                            step   <= 3'd0;
                            state  <= ST_A_FEED;
                        end else begin
                            state <= ST_IDLE;
                        end
                    end
                end

                // Window, conjugate and send x[first + k] to the analysis FFT.
                ST_A_FEED: begin
                    case (step)
                        3'd0: begin
                            ring_addr <= first + k;
                            win_addr  <= k;
                            step      <= 3'd1;
                        end
                        3'd1: step <= 3'd2;
                        3'd2: begin
                            mul_a <= op_a16(ring_re);
                            mul_b <= {2'b00, win_q};
                            step  <= 3'd3;
                        end
                        3'd3: begin
                            xw_re <= rnd15[15:0];
                            mul_a <= op_a16(ring_im);
                            step  <= 3'd4;
                        end
                        3'd4: begin
                            fa_in_data  <= {xw_re, sat16(-rnd15)};
                            fa_in_valid <= 1'b1;
                            step        <= 3'd5;
                        end
                        default: begin
                            if (fa_in_ready) begin
                                fa_in_valid <= 1'b0;
                                k           <= k + 1'b1;
                                step        <= 3'd0;
                                if (k == LAST) begin
                                    k     <= {AW{1'b0}};
                                    sum   <= 44'd0;
                                    state <= ST_A_RECV;
                                end
                            end
                        end
                    endcase
                end

                // Bin k from the analysis FFT: conjugate, store, average;
                // the first marking pass's sum (every bin unmarked) is
                // accumulated here.
                ST_A_RECV: begin
                    case (step)
                        3'd0: begin
                            fa_out_ready <= 1'b1;
                            if (fa_out_valid && fa_out_ready) begin
                                fa_out_ready <= 1'b0;
                                b_re     <= fa_out_data[31:16];
                                b_im     <= sat16(-$signed({{48{fa_out_data[15]}},
                                                             fa_out_data[15:0]}));
                                avg_addr <= k;
                                step     <= 3'd1;
                            end
                        end
                        3'd1: begin
                            mul_a <= op_a16(b_re);
                            mul_b <= op_b16(b_re);
                            step  <= 3'd2;
                        end
                        3'd2: begin
                            power <= mul_p64;
                            mul_a <= op_a16(b_im);
                            mul_b <= op_b16(b_im);
                            step  <= 3'd3;
                        end
                        3'd3: begin
                            power <= power + mul_p64;
                            step  <= 3'd4;
                        end
                        default: begin
                            avg_we    <= 1'b1;  avg_wd  <= avg_next[31:0];
                            bins_we   <= 1'b1;  bins_wd <= {b_re, b_im};  bins_addr <= k;
                            mark_we   <= 1'b1;  mark_wd <= 3'd0;          mark_addr <= k;
                            sum       <= sum + avg_next[43:0];
                            k         <= k + 1'b1;
                            step      <= 3'd0;
                            if (k == LAST) begin
                                count  <= N;
                                pass   <= 3'd0;
                                marked <= {(AW+1){1'b0}};
                                state  <= ST_M_K;
                            end
                        end
                    endcase
                end

                // Sum and count over the bins still unmarked.
                ST_M_SUM: begin
                    case (step)
                        3'd0: begin
                            avg_addr  <= k;
                            mark_addr <= k;
                            step      <= 3'd1;
                        end
                        3'd1: step <= 3'd2;
                        default: begin
                            if (mark_q == 3'd0) begin
                                sum   <= sum + {12'd0, avg_q};
                                count <= count + 1'b1;
                            end
                            k    <= k + 1'b1;
                            step <= 3'd0;
                            if (k == LAST) begin
                                state <= ST_M_K;
                            end
                        end
                    endcase
                end

                // Line limit for this pass; no unmarked bin means no line.
                ST_M_K: begin
                    case (step)
                        3'd0: begin
                            mul_a <= {1'b0, sum[42:0]};
                            mul_b <= {2'b00, threshold_q4};
                            step  <= 3'd1;
                        end
                        default: begin
                            k_lim <= mul_p64;
                            k     <= {AW{1'b0}};
                            hits  <= {(AW+1){1'b0}};
                            step  <= 3'd0;
                            state <= (count == {(AW+1){1'b0}}) ? ST_M_DONE : ST_M_SCAN;
                        end
                    endcase
                end

                ST_M_SCAN: begin
                    case (step)
                        3'd0: begin
                            avg_addr  <= k;
                            mark_addr <= k;
                            step      <= 3'd1;
                        end
                        3'd1: step <= 3'd2;
                        3'd2: begin
                            mul_a <= {12'd0, avg_q};
                            mul_b <= {{(13-AW){1'b0}}, count, 4'b0000};  // count * 16 <= 2^15
                            step  <= 3'd3;
                        end
                        default: begin
                            step <= 3'd0;
                            if (eligible && line_lhs > k_lim) begin
                                hits  <= hits + 1'b1;
                                g     <= 3'd0;
                                state <= ST_M_GUARD;
                            end else begin
                                k <= k + 1'b1;
                                if (k == LAST) begin
                                    state <= ST_M_DONE;  // decides on hits
                                end
                            end
                        end
                    endcase
                end

                // Mark bins k-GUARD .. k+GUARD (mod N) that are unmarked.
                ST_M_GUARD: begin
                    case (step)
                        3'd0: begin
                            mark_addr <= guard_idx;
                            step      <= 3'd1;
                        end
                        3'd1: step <= 3'd2;
                        default: begin
                            if (mark_q == 3'd0) begin
                                mark_we <= 1'b1;
                                mark_wd <= pass + 3'd1;
                                marked  <= marked + 1'b1;
                            end
                            g    <= g + 1'b1;
                            step <= 3'd0;
                            if (g == 2 * GUARD) begin
                                k     <= k + 1'b1;
                                state <= (k == LAST) ? ST_M_DONE : ST_M_SCAN;
                            end
                        end
                    endcase
                end

                // End of a pass (or of marking): another pass if this one
                // found lines and passes remain, else report and resynthesize.
                ST_M_DONE: begin
                    if (hits != {(AW+1){1'b0}} && pass != MAX_PASSES - 1) begin
                        pass  <= pass + 1'b1;
                        sum   <= 44'd0;
                        count <= {(AW+1){1'b0}};
                        k     <= {AW{1'b0}};
                        step  <= 3'd0;
                        state <= ST_M_SUM;
                    end else begin
                        mon_valid   <= 1'b1;
                        mon_excised <= excised16[7:0];
                        mon_capped  <= (marked > MAX_EXC);
                        k           <= {AW{1'b0}};
                        selected    <= {(AW+1){1'b0}};
                        step        <= 3'd0;
                        state       <= (marked == {(AW+1){1'b0}}) ? ST_IDLE : ST_S_FEED;
                    end
                end

                // Bin k to the resynthesis FFT: kept if it is one of the
                // first MAX_EXCISED marked bins, else zero.
                ST_S_FEED: begin
                    case (step)
                        3'd0: begin
                            bins_addr <= k;
                            mark_addr <= k;
                            step      <= 3'd1;
                        end
                        3'd1: step <= 3'd2;
                        3'd2: begin
                            if (mark_q != 3'd0 && selected < MAX_EXC) begin
                                fs_in_data <= bins_q;
                                selected   <= selected + 1'b1;
                            end else begin
                                fs_in_data <= 32'd0;
                            end
                            fs_in_valid <= 1'b1;
                            step        <= 3'd3;
                        end
                        default: begin
                            if (fs_in_ready) begin
                                fs_in_valid <= 1'b0;
                                k           <= k + 1'b1;
                                step        <= 3'd0;
                                if (k == LAST) begin
                                    k     <= {AW{1'b0}};
                                    state <= ST_S_RECV;
                                end
                            end
                        end
                    endcase
                end

                // Line sample n into acc[first + n].
                ST_S_RECV: begin
                    case (step)
                        3'd0: begin
                            fs_out_ready <= 1'b1;
                            if (fs_out_valid && fs_out_ready) begin
                                fs_out_ready <= 1'b0;
                                b_re     <= fs_re;
                                b_im     <= fs_im;
                                acc_addr <= first + k;
                                step     <= 3'd1;
                            end
                        end
                        3'd1: step <= 3'd2;
                        default: begin
                            acc_we <= 1'b1;
                            acc_wd <= {acc_re + {{2{b_re[15]}}, b_re},
                                       acc_im + {{2{b_im[15]}}, b_im}};
                            k      <= k + 1'b1;
                            step   <= 3'd0;
                            if (k == LAST) begin
                                state <= ST_IDLE;
                            end
                        end
                    endcase
                end

                default: state <= ST_CLEAR;
            endcase
        end
    end

    // Unused by design: TLAST in has no framing to honor; the FFT sizes
    // are constants known valid; the FFTs' TLAST is implied by counting N
    // beats; the products' high bits are sign bits of values that fit.
    wire unused_ok = &{1'b0, s_axis_tlast, fa_size_invalid, fs_size_invalid, fa_out_last,
                       fs_out_last, rnd15[63:16], avg_next[63:44], excised16[15:8], 1'b0};

endmodule
