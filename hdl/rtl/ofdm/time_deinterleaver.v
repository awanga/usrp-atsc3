// SPDX-License-Identifier: CERN-OHL-W-2.0
// SPDX-FileCopyrightText: 2026 Alfred Wanga
//
// time_deinterleaver.v — PLP time de-interleaving with FEC Block alignment
// (A/322 Sections 7.1, 9.3)
//
// Port of lib/framing/plp_time_deinterleaver.h (PlpTimeDeinterleaver): a
// PLP's data cells, Subframe by Subframe, to its FEC Blocks, each block's
// first cell flagged (TUSER) and last cell marked (TLAST).
//   - CTI (cfg_mode 1): cells go through cti_deinterleaver.v. On the first
//     Subframe, and whenever a Subframe's L1D_plp_CTI_start_row disagrees
//     with the commutator (a missed Subframe: resyncs counts it), the CTI
//     restarts with its commutator at start_row mod Nrows and the first
//     FEC Block leaves C + Nrows (Nrows-1) cells later, with
//     C = F - Nrows ((start_row + F) mod Nrows) (9.3). C < 0 cannot be
//     signalled by a transmitter: the Subframe is skipped and
//     signalling_invalid set.
//   - No time interleaving (cfg_mode 0): FEC Blocks start at
//     L1D_plp_fec_block_start of the first Subframe that signals one
//     (0x7fff: none begins there) and then continue.
//   - Intra-Subframe HTI (cfg_mode 2): the interleaving frame of
//     L1D_plp_HTI_num_fec_blocks + 1 FEC Blocks splits into N_TI =
//     L1D_plp_HTI_num_ti_blocks + 1 TI Blocks (smaller first, 7.1.5.1),
//     N_FEC_TI_MAX = ceil((L1D_plp_HTI_num_fec_blocks_max + 1) / N_TI)
//     columns. Each TI Block's cells are written to the addresses the
//     Twisted Block Interleaver read them from (7.1.5.4: theta =
//     Ncells C_i + R_i, virtual columns skipped), then read out in order,
//     through cell_deinterleaver.v when L1D_plp_HTI_cell_interleaver is
//     set. Cells past the interleaving frame are discarded; nothing
//     carries across Subframes. Signalling the C++ rejects (a TI Block of
//     more than N_FEC_TI_MAX or of no FEC Blocks, the Cell Interleaver
//     with a block size it cannot take) sets signalling_invalid and
//     stops the Subframe the same way.
//   A FEC Block cut short by a CTI restart is never completed: the next
//   cell out has TUSER set, and the consumer drops the partial block.
//
// Interface contract:
//   - cfg_mode, cfg_block_cells (Ncells, Table 6.14) and cfg_cti_rows
//     (Nrows, Table 9.26) are validated and LATCHED while rst is high.
//     cfg_mode 3, cfg_block_cells 0 or above MAX_BLOCK_CELLS, or (CTI)
//     cfg_cti_rows outside 2..MAX_ROWS set cfg_invalid; the block then
//     accepts and discards everything (the C++ refuses the configuration).
//   - s_begin (valid/ready with the begin_* fields, the Subframe's
//     L1-Detail values for the PLP) must be presented before the
//     Subframe's first cell; while s_begin_tvalid is high no cell is
//     accepted, and it is accepted once the previous Subframe's cells have
//     been processed (an HTI TI Block in progress is abandoned, as in the
//     C++). A begin takes up to about 2 Nrows + 70 cycles (CTI) or
//     N_FEC_TI_MAX + 70 cycles (HTI) before cells flow again.
//   - Cells outside an active Subframe are accepted and discarded.
//   - capacity_exceeded (sticky): an HTI TI Block of N_FEC_TI_MAX Ncells
//     cells does not fit MAX_TI_CELLS; the Subframe is skipped. This is
//     an RTL limit, not one of the C++.
//   - m_axis_tdata/tuser/tlast hold while m_axis_tvalid is high and
//     unaccepted. Cycles: a few per cell (CTI, none); about N_FEC_TI_MAX
//     Ncells address candidates plus a few per cell (HTI), more with the
//     Cell de-interleaver (throughput is budgeted later).
//
// AXI4-S: TDATA=cell (DATA_W bits, untouched) TVALID TREADY in;
// TDATA=cell TUSER(first cell of a FEC Block) TVALID TREADY TLAST(FEC
// Block) out.

`include "axi4s_types.vh"

module time_deinterleaver #(
    parameter DATA_W          = 64,
    parameter MAX_ROWS        = 1024,
    parameter RW              = 11,  // holds MAX_ROWS; MAX_ROWS <= 2^(RW-1) <= 1024
    parameter MEM_AW          = 19,  // holds MAX_ROWS (MAX_ROWS-1) / 2
    parameter MAX_BLOCK_CELLS = 32768,
    parameter MAX_TI_CELLS    = 131072,
    parameter TI_AW           = 17   // holds MAX_TI_CELLS - 1
) (
    input  wire              clk,
    input  wire              rst,  // synchronous, active-high

    input  wire [1:0]        cfg_mode,  // 0 none, 1 CTI, 2 HTI
    input  wire [15:0]       cfg_block_cells,
    input  wire [RW-1:0]     cfg_cti_rows,
    output reg               cfg_invalid,

    input  wire              s_begin_tvalid,
    output reg               s_begin_tready,
    input  wire [14:0]       begin_fec_block_start,
    input  wire [21:0]       begin_cti_fec_block_start,
    input  wire [10:0]       begin_cti_start_row,
    input  wire [3:0]        begin_hti_num_ti_blocks,
    input  wire [11:0]       begin_hti_num_fec_blocks_max,
    input  wire [11:0]       begin_hti_num_fec_blocks,
    input  wire              begin_hti_cell_interleaver,

    output reg  [15:0]       resyncs,
    output reg               signalling_invalid,
    output reg               capacity_exceeded,

    `AXI4S_SLAVE(s_axis, DATA_W),
    `AXI4S_MASTER(m_axis, DATA_W),
    output reg               m_axis_tuser
);

    localparam [1:0] MODE_CTI = 2'd1, MODE_HTI = 2'd2;  // 0: no time interleaving
    localparam [27:0] MAX_TI_CELLS_W = MAX_TI_CELLS;
    localparam [16:0] MAX_BLOCK_CELLS_W = MAX_BLOCK_CELLS;
    localparam [RW-1:0] MAX_ROWS_R = MAX_ROWS;

    localparam [4:0]
        S_DISCARD   = 5'd0,   // invalid configuration
        S_RUN       = 5'd1,   // no TI / CTI: streaming
        S_DIV       = 5'd2,   // restoring divide, then div_ret
        S_MUL       = 5'd3,   // add loop, then mul_ret
        B_SROW      = 5'd4,   // CTI begin: start_row mod Nrows known
        B_X         = 5'd5,   //   (start_row + F) mod Nrows known
        B_C         = 5'd6,   //   Nrows ((start_row + F) mod Nrows) known
        B_RESTART   = 5'd7,   //   Nrows (Nrows-1) known: restart the CTI
        H_BEGIN     = 5'd8,   // HTI begin
        H_MAX       = 5'd9,   //   N_FEC_TI_MAX known
        H_SPLIT     = 5'd10,  //   FEC Blocks / N_TI known
        H_CAP       = 5'd11,  //   Ncells N_FEC_TI_MAX known
        H_IDLE      = 5'd12,  // HTI: discarding until a begin
        T_START     = 5'd13,  // TI Block s
        T_WRITE_GO  = 5'd14,  //   virtual cells known
        T_WRITE     = 5'd15,  //   TBI address candidates
        T_DROP      = 5'd16,  //   inconsistent TI Block: take its cells
        T_ZERO      = 5'd17,  //   TI Block of no FEC Blocks: take one cell
        T_READ_ADDR = 5'd18,  //   read out in order
        T_READ_PUSH = 5'd19,
        T_READ_WAIT = 5'd20,  //   Cell de-interleaver still emitting
        T_NEXT      = 5'd21,
        T_DROP_GO   = 5'd22;  //   cells of the inconsistent TI Block known

    //--------------------------------------------------------------------
    // Latched configuration
    //--------------------------------------------------------------------
    wire rows_ok_now  = (cfg_cti_rows >= 2) && (cfg_cti_rows <= MAX_ROWS_R);
    wire cfg_bad_now  = (cfg_mode == 2'd3) || (cfg_block_cells == 16'd0) ||
                        ({1'b0, cfg_block_cells} > MAX_BLOCK_CELLS_W) ||
                        (cfg_mode == MODE_CTI && !rows_ok_now);
    reg [1:0]    mode;
    reg [15:0]   bc;         // Ncells
    reg [RW-1:0] rows;       // Nrows

    //--------------------------------------------------------------------
    // State
    //--------------------------------------------------------------------
    reg [4:0]  state;
    reg        started, skip;
    reg [22:0] out_index;    // outputs dropped since the start
    reg [22:0] block_start;
    reg        aligned;      // out_index >= block_start
    reg [15:0] block_pos;    // cells of the current FEC Block emitted

    // Divide (S_DIV): div_quo = div_num / div_den, div_rem = remainder.
    reg [22:0] div_quo;
    reg [11:0] div_rem;
    reg [11:0] div_den;
    reg [4:0]  div_cnt;
    reg [4:0]  div_ret;
    // Product (S_MUL): mul_acc = mul_add * mul_cnt (as given).
    reg [27:0] mul_acc;
    reg [15:0] mul_add;
    reg [12:0] mul_cnt;
    reg [4:0]  mul_ret;

    // The begin_* fields, latched on the handshake
    reg [10:0] b_start_row;
    reg [3:0]  b_ti_blocks;
    reg [11:0] b_fec_max, b_fec_blocks;
    reg        b_cell_il;
    always @(posedge clk) begin
        if (s_begin_tvalid && s_begin_tready) begin
            b_start_row  <= begin_cti_start_row;
            b_ti_blocks  <= begin_hti_num_ti_blocks;
            b_fec_max    <= begin_hti_num_fec_blocks_max;
            b_fec_blocks <= begin_hti_num_fec_blocks;
            b_cell_il    <= begin_hti_cell_interleaver;
        end
    end

    // CTI begin
    reg [RW-1:0] srow;       // start_row mod Nrows
    reg [22:0]   c_cells;    // C
    reg [21:0]   f_r;

    // HTI
    reg [4:0]  n_ti;         // N_TI
    reg [12:0] if_blocks;    // FEC Blocks in the interleaving frame
    reg [12:0] ncols;        // N_FEC_TI_MAX
    reg [12:0] fec_small;        // if_blocks / N_TI
    reg [4:0]  big_from;     // TI Blocks from this s hold fec_small + 1
    reg        cell_il;
    reg [27:0] cap;          // Ncells N_FEC_TI_MAX
    reg [4:0]  ti_s;         // TI Block s
    reg [12:0] vcols;        // its virtual columns
    reg [27:0] virt;         // Ncells vcols
    reg [27:0] ti_cells;     // Ncells nfec
    reg [27:0] drop_left;
    // TBI candidate i: R_i = tr, C_i = tc, theta = tt; tq = floor(i / Ncells)
    reg [15:0] tr;
    reg [12:0] tc, tq;
    reg [27:0] tt, tcol;
    reg [27:0] ra;           // readout address
    reg [27:0] emitted;      // cells of the TI Block emitted

    reg [DATA_W-1:0] ti_mem [0:MAX_TI_CELLS-1];
    reg [DATA_W-1:0] ti_rd;

    // Output register
    reg out_valid;
    wire out_free = !out_valid || m_axis_tready;
    always @(*) m_axis_tvalid = out_valid;

    wire active = started && !skip;

    //--------------------------------------------------------------------
    // CTI and Cell de-interleaver
    //--------------------------------------------------------------------
    reg               cti_s_valid, cti_m_ready, cti_restart;
    wire              cti_s_ready, cti_m_valid, cti_restart_ready, cti_m_last;
    wire [DATA_W-1:0] cti_m_data;
    wire [RW-1:0]     cti_commutator;
    wire              cti_rows_invalid, cti_row_invalid;

    cti_deinterleaver #(
        .DATA_W(DATA_W), .MAX_ROWS(MAX_ROWS), .RW(RW), .MEM_AW(MEM_AW)
    ) cti (
        .clk(clk), .rst(rst),
        .cfg_rows(cfg_cti_rows), .cfg_rows_invalid(cti_rows_invalid),
        .restart_valid(cti_restart), .restart_ready(cti_restart_ready),
        .restart_row(srow), .restart_row_invalid(cti_row_invalid),
        .commutator(cti_commutator),
        .s_axis_tdata(s_axis_tdata), .s_axis_tvalid(cti_s_valid),
        .s_axis_tready(cti_s_ready), .s_axis_tlast(1'b0),
        .m_axis_tdata(cti_m_data), .m_axis_tvalid(cti_m_valid),
        .m_axis_tready(cti_m_ready), .m_axis_tlast(cti_m_last)
    );

    reg               cdi_s_valid, cdi_m_ready;
    wire              cdi_s_ready, cdi_m_valid, cdi_m_last, cdi_invalid;
    wire [DATA_W-1:0] cdi_m_data;

    cell_deinterleaver #(
        .DATA_W(DATA_W), .MAX_CELLS(MAX_BLOCK_CELLS)
    ) cdi (
        .clk(clk), .rst(rst),
        .cfg_num_cells(cfg_block_cells), .cfg_num_cells_invalid(cdi_invalid),
        .s_axis_tdata(ti_rd), .s_axis_tvalid(cdi_s_valid), .s_axis_tready(cdi_s_ready),
        .s_axis_tlast(1'b0), .s_axis_tuser(ra == 28'd0),
        .m_axis_tdata(cdi_m_data), .m_axis_tvalid(cdi_m_valid),
        .m_axis_tready(cdi_m_ready), .m_axis_tlast(cdi_m_last)
    );

    //--------------------------------------------------------------------
    // Handshakes
    //--------------------------------------------------------------------
    wire cti_idle = cti_restart_ready && !cti_m_valid;
    wire tbi_real = (tc >= vcols);  // candidate is not a virtual cell
    wire in_cti   = (state == S_RUN) && (mode == MODE_CTI) && active;

    always @(*) begin
        s_begin_tready = 1'b0;
        s_axis_tready  = 1'b0;
        cti_s_valid    = 1'b0;
        cti_m_ready    = 1'b0;
        cdi_s_valid    = 1'b0;
        cdi_m_ready    = 1'b0;
        cti_restart    = (state == B_RESTART);
        case (state)
            S_DISCARD: begin
                s_begin_tready = 1'b1;
                s_axis_tready  = !s_begin_tvalid;
            end
            S_RUN: begin
                s_begin_tready = (mode != MODE_CTI) || cti_idle;
                if (!active) begin
                    s_axis_tready = !s_begin_tvalid;
                end else if (mode == MODE_CTI) begin
                    cti_s_valid   = s_axis_tvalid && !s_begin_tvalid;
                    s_axis_tready = cti_s_ready && !s_begin_tvalid;
                end else begin
                    s_axis_tready = !s_begin_tvalid && (!aligned || out_free);
                end
                cti_m_ready = in_cti && (!aligned || out_free);
            end
            H_IDLE, T_DROP, T_ZERO: begin
                s_begin_tready = 1'b1;
                s_axis_tready  = !s_begin_tvalid;
            end
            T_WRITE: begin
                s_begin_tready = 1'b1;
                s_axis_tready  = tbi_real && !s_begin_tvalid;
            end
            T_READ_PUSH: begin
                cdi_s_valid = cell_il;
            end
            default: ;
        endcase
        if (state == T_READ_ADDR || state == T_READ_PUSH || state == T_READ_WAIT) begin
            cdi_m_ready = cell_il && out_free;
        end
    end

    wire in_fire    = s_axis_tvalid && s_axis_tready;
    wire begin_fire = s_begin_tvalid && s_begin_tready;
    wire cti_out    = cti_m_valid && cti_m_ready;
    wire cdi_out    = cdi_m_valid && cdi_m_ready;
    wire last_r     = (tr == bc - 1'b1);
    // theta - virtual cells: below Ncells N_FEC_TI_MAX <= MAX_TI_CELLS.
    wire [27:0]       ti_wa_full = tt - virt;
    wire [TI_AW-1:0]  ti_wa      = ti_wa_full[TI_AW-1:0];

    // Restoring divide step: the shifted remainder is below 2 div_den.
    wire [12:0] div_shift = {div_rem, div_quo[22]};
    wire [13:0] div_sub   = {1'b0, div_shift} - {2'b00, div_den};
    wire        div_fits  = !div_sub[13];

    // Signed C = F - Nrows ((start_row + F) mod Nrows); the product is
    // below Nrows^2 <= 2^20.
    wire [23:0] c_signed = {2'b00, f_r} - {1'b0, mul_acc[22:0]};

    task emit;
        input [DATA_W-1:0] d;
        begin
            out_valid    <= 1'b1;
            m_axis_tdata <= d;
            m_axis_tuser <= (block_pos == 16'd0);
            m_axis_tlast <= (block_pos == bc - 1'b1);
            block_pos    <= (block_pos == bc - 1'b1) ? 16'd0 : block_pos + 1'b1;
        end
    endtask

    always @(posedge clk) begin
        if (rst) begin
            cfg_invalid        <= cfg_bad_now;
            mode               <= cfg_mode;
            bc                 <= cfg_block_cells;
            rows               <= cfg_cti_rows;
            state              <= cfg_bad_now ? S_DISCARD :
                                  (cfg_mode == MODE_HTI) ? H_IDLE : S_RUN;
            started            <= 1'b0;
            skip               <= 1'b1;
            out_index          <= 23'd0;
            block_start        <= 23'd0;
            aligned            <= 1'b0;
            block_pos          <= 16'd0;
            resyncs            <= 16'd0;
            signalling_invalid <= 1'b0;
            capacity_exceeded  <= 1'b0;
            div_quo <= 23'd0; div_rem <= 12'd0; div_den <= 12'd0; div_cnt <= 5'd0;
            div_ret <= S_RUN;
            mul_acc <= 28'd0; mul_add <= 16'd0; mul_cnt <= 13'd0; mul_ret <= S_RUN;
            srow <= {RW{1'b0}}; c_cells <= 23'd0; f_r <= 22'd0;
            n_ti <= 5'd1; if_blocks <= 13'd0; ncols <= 13'd0; fec_small <= 13'd0;
            big_from <= 5'd0; cell_il <= 1'b0; cap <= 28'd0; ti_s <= 5'd0;
            vcols <= 13'd0; virt <= 28'd0; ti_cells <= 28'd0;
            drop_left <= 28'd0;
            tr <= 16'd0; tc <= 13'd0; tq <= 13'd0; tt <= 28'd0; tcol <= 28'd0;
            ra <= 28'd0; emitted <= 28'd0;
            ti_rd        <= {DATA_W{1'b0}};
            out_valid    <= 1'b0;
            m_axis_tdata <= {DATA_W{1'b0}};
            m_axis_tuser <= 1'b0;
            m_axis_tlast <= 1'b0;
        end else begin
            if (out_valid && m_axis_tready) begin
                out_valid <= 1'b0;
            end

            case (state)
                S_DISCARD: ;

                //--------------------------------------------------------
                // No time interleaving and CTI
                //--------------------------------------------------------
                S_RUN: begin
                    if (begin_fire) begin
                        if (mode == MODE_CTI) begin
                            f_r     <= begin_cti_fec_block_start;
                            div_quo <= {12'd0, begin_cti_start_row};
                            div_rem <= 12'd0;
                            div_den <= {{(12-RW){1'b0}}, rows};
                            div_cnt <= 5'd23;
                            div_ret <= B_SROW;
                            state   <= S_DIV;
                        end else begin
                            skip <= 1'b0;
                            if (!started) begin
                                if (begin_fec_block_start == 15'h7fff) begin
                                    skip <= 1'b1;
                                end else begin
                                    started     <= 1'b1;
                                    out_index   <= 23'd0;
                                    block_start <= {8'd0, begin_fec_block_start};
                                    aligned     <= (begin_fec_block_start == 15'd0);
                                    block_pos   <= 16'd0;
                                end
                            end
                        end
                    end else if (mode == MODE_CTI) begin
                        if (cti_out) begin
                            if (aligned) begin
                                emit(cti_m_data);
                            end else begin
                                out_index <= out_index + 1'b1;
                                aligned   <= (out_index + 1'b1 == block_start);
                            end
                        end
                    end else if (in_fire && active) begin
                        if (aligned) begin
                            emit(s_axis_tdata);
                        end else begin
                            out_index <= out_index + 1'b1;
                            aligned   <= (out_index + 1'b1 == block_start);
                        end
                    end
                end

                S_DIV: begin
                    if (div_cnt == 5'd0) begin
                        state <= div_ret;
                    end else begin
                        div_rem <= div_fits ? div_sub[11:0] : div_shift[11:0];
                        div_quo <= {div_quo[21:0], div_fits};
                        div_cnt <= div_cnt - 1'b1;
                    end
                end

                S_MUL: begin
                    if (mul_cnt == 13'd0) begin
                        state <= mul_ret;
                    end else begin
                        mul_acc <= mul_acc + {12'd0, mul_add};
                        mul_cnt <= mul_cnt - 1'b1;
                    end
                end

                B_SROW: begin
                    srow <= div_rem[RW-1:0];
                    if (started && cti_commutator != div_rem[RW-1:0]) begin
                        resyncs <= resyncs + 1'b1;
                        started <= 1'b0;
                    end
                    skip <= 1'b0;
                    if (started && cti_commutator == div_rem[RW-1:0]) begin
                        state <= S_RUN;
                    end else begin
                        div_quo <= {1'b0, f_r} + {12'd0, b_start_row};
                        div_rem <= 12'd0;
                        div_cnt <= 5'd23;
                        div_ret <= B_X;
                        state   <= S_DIV;
                    end
                end

                B_X: begin
                    mul_acc <= 28'd0;
                    mul_add <= {{(16-RW){1'b0}}, rows};
                    mul_cnt <= {1'b0, div_rem};
                    mul_ret <= B_C;
                    state   <= S_MUL;
                end

                B_C: begin
                    if (c_signed[23]) begin
                        skip               <= 1'b1;
                        signalling_invalid <= 1'b1;
                        state              <= S_RUN;
                    end else begin
                        c_cells <= c_signed[22:0];
                        mul_acc <= 28'd0;
                        mul_add <= {{(16-RW){1'b0}}, rows};
                        mul_cnt <= {{(13-RW){1'b0}}, rows - 1'b1};
                        mul_ret <= B_RESTART;
                        state   <= S_MUL;
                    end
                end

                B_RESTART: begin
                    if (cti_restart_ready) begin
                        started     <= 1'b1;
                        out_index   <= 23'd0;
                        block_start <= c_cells + mul_acc[22:0];
                        aligned     <= (c_cells + mul_acc[22:0] == 23'd0);
                        block_pos   <= 16'd0;
                        state       <= S_RUN;
                    end
                end

                //--------------------------------------------------------
                // HTI
                //--------------------------------------------------------
                H_IDLE: begin
                    if (begin_fire) begin
                        state <= H_BEGIN;
                    end
                end

                H_BEGIN: begin
                    started   <= 1'b0;
                    skip      <= 1'b1;
                    n_ti      <= {1'b0, b_ti_blocks} + 1'b1;
                    if_blocks <= {1'b0, b_fec_blocks} + 1'b1;
                    cell_il   <= b_cell_il;
                    // ceil((max + 1) / N_TI) = (max + N_TI) / N_TI
                    div_quo   <= {11'd0, b_fec_max} + {19'd0, b_ti_blocks} + 23'd1;
                    div_rem   <= 12'd0;
                    div_den   <= {8'd0, b_ti_blocks} + 12'd1;
                    div_cnt   <= 5'd23;
                    div_ret   <= H_MAX;
                    state     <= S_DIV;
                end

                H_MAX: begin
                    ncols   <= div_quo[12:0];
                    div_quo <= {10'd0, if_blocks};
                    div_rem <= 12'd0;
                    div_cnt <= 5'd23;
                    div_ret <= H_SPLIT;
                    state   <= S_DIV;
                end

                H_SPLIT: begin
                    fec_small    <= div_quo[12:0];
                    big_from <= n_ti - div_rem[4:0];
                    if (cell_il && cdi_invalid) begin
                        signalling_invalid <= 1'b1;
                        state              <= H_IDLE;
                    end else begin
                        mul_acc <= 28'd0;
                        mul_add <= bc;
                        mul_cnt <= ncols;
                        mul_ret <= H_CAP;
                        state   <= S_MUL;
                    end
                end

                H_CAP: begin
                    cap <= mul_acc;
                    if (mul_acc > MAX_TI_CELLS_W) begin
                        capacity_exceeded <= 1'b1;
                        state             <= H_IDLE;
                    end else if (fec_small > ncols) begin
                        signalling_invalid <= 1'b1;
                        state              <= H_IDLE;
                    end else begin
                        started   <= 1'b1;
                        skip      <= 1'b0;
                        ti_s      <= 5'd0;
                        block_pos <= 16'd0;
                        state     <= T_START;
                    end
                end

                T_START: begin
                    if (ti_s == n_ti) begin
                        state <= H_IDLE;  // past the interleaving frame
                    end else begin
                        vcols <= ncols - ((ti_s < big_from) ? fec_small : fec_small + 1'b1);
                        mul_acc <= 28'd0;
                        mul_add <= bc;
                        if (((ti_s < big_from) ? fec_small : fec_small + 1'b1) == 13'd0) begin
                            signalling_invalid <= 1'b1;
                            state              <= T_ZERO;
                        end else if (((ti_s < big_from) ? fec_small : fec_small + 1'b1) > ncols) begin
                            signalling_invalid <= 1'b1;
                            mul_cnt            <= fec_small + 1'b1;
                            mul_ret            <= T_DROP_GO;
                            state              <= S_MUL;
                        end else begin
                            mul_cnt <= ncols - ((ti_s < big_from) ? fec_small : fec_small + 1'b1);
                            mul_ret <= T_WRITE_GO;
                            state   <= S_MUL;
                        end
                    end
                end

                T_ZERO: begin
                    if (begin_fire) begin
                        state <= H_BEGIN;
                    end else if (in_fire) begin
                        state <= H_IDLE;
                    end
                end

                T_DROP_GO: begin
                    drop_left <= mul_acc;
                    state     <= T_DROP;
                end

                // The C++ takes the TI Block's cells, then gives up on the
                // interleaving frame.
                T_DROP: begin
                    if (begin_fire) begin
                        state <= H_BEGIN;
                    end else if (in_fire) begin
                        drop_left <= drop_left - 1'b1;
                        if (drop_left == 28'd1) begin
                            state <= H_IDLE;
                        end
                    end
                end

                T_WRITE_GO: begin
                    virt     <= mul_acc;
                    ti_cells <= cap - mul_acc;
                    tr       <= 16'd0;
                    tc       <= 13'd0;
                    tq       <= 13'd0;
                    tt       <= 28'd0;
                    tcol     <= 28'd0;
                    state    <= T_WRITE;
                end

                T_WRITE: begin
                    if (begin_fire) begin
                        state <= H_BEGIN;
                    end else if (!tbi_real || in_fire) begin
                        if (in_fire) begin
                            ti_mem[ti_wa] <= s_axis_tdata;
                        end
                        if (last_r) begin
                            if (tq == ncols - 1'b1) begin
                                ra      <= 28'd0;
                                emitted <= 28'd0;
                                state   <= T_READ_ADDR;
                            end else begin
                                tr   <= 16'd0;
                                tq   <= tq + 1'b1;
                                tc   <= tq + 1'b1;
                                tcol <= tcol + {12'd0, bc};
                                tt   <= tcol + {12'd0, bc};
                            end
                        end else begin
                            tr <= tr + 1'b1;
                            if (tc == ncols - 1'b1) begin
                                tc <= 13'd0;
                                tt <= {12'd0, tr} + 28'd1;
                            end else begin
                                tc <= tc + 1'b1;
                                tt <= tt + {12'd0, bc} + 28'd1;
                            end
                        end
                    end
                end

                T_READ_ADDR: begin
                    if (ra == ti_cells) begin
                        state <= T_READ_WAIT;
                    end else begin
                        ti_rd <= ti_mem[ra[TI_AW-1:0]];
                        state <= T_READ_PUSH;
                    end
                end

                T_READ_PUSH: begin
                    if (cell_il) begin
                        if (cdi_s_ready) begin
                            ra    <= ra + 1'b1;
                            state <= T_READ_ADDR;
                        end
                    end else if (out_free) begin
                        emit(ti_rd);
                        emitted <= emitted + 1'b1;
                        ra      <= ra + 1'b1;
                        state   <= T_READ_ADDR;
                    end
                end

                T_READ_WAIT: begin
                    if (emitted == ti_cells) begin
                        state <= T_NEXT;
                    end
                end

                T_NEXT: begin
                    ti_s  <= ti_s + 1'b1;
                    state <= T_START;
                end

                default: state <= cfg_bad_now ? S_DISCARD : S_RUN;
            endcase

            if (cdi_out) begin
                emit(cdi_m_data);
                emitted <= emitted + 1'b1;
            end
        end
    end

    wire unused_ok = &{1'b0, s_axis_tlast, cti_m_last, cdi_m_last, cti_rows_invalid,
                       cti_row_invalid, ti_wa_full[27:TI_AW], div_sub[12], 1'b0};

endmodule
