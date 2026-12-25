// SPDX-License-Identifier: CERN-OHL-W-2.0
// SPDX-FileCopyrightText: 2026 Alfred Wanga
//
// cti_deinterleaver.v — inverse of the A/322 Section 7.1.4 Convolutional
// Time Interleaver
//
// Port of lib/ofdm/time_deinterleaver.h CtiDeinterleaver: Nrows delay
// lines, line k holding Nrows-1-k cells, visited one per cell by a
// commutator. A visit to line k returns the cell written there
// Nrows-1-k visits earlier and stores the new one, so each cell is delayed
// Nrows (Nrows-1) cells through interleaver and de-interleaver. The lines
// share one RAM: line k starts at base(k) = sum over j < k of Nrows-1-j,
// and a per-line pointer pos(k) cycles through its cells.
//
// Interface contract:
//   - cfg_rows (Nrows, Table 9.26 or any value 2..MAX_ROWS) is validated
//     and LATCHED while rst is high; outside 2..MAX_ROWS sets
//     cfg_rows_invalid and Nrows = 2 is used.
//   - restart (valid/ready, restart_row < Nrows): places the commutator at
//     restart_row and clears the line pointers, like configure() plus
//     set_commutator(); it takes about Nrows cycles. A restart_row >=
//     Nrows sets restart_row_invalid (sticky) and row 0 is used. Reset does
//     a restart at row 0. A pending restart takes priority over the next
//     cell.
//   - The RAM is not cleared: until a line has been visited Nrows-1-k
//     times since the restart, its outputs are whatever the RAM held (the
//     C++ returns zero cells). Callers discard them: every cell from
//     output Nrows (Nrows-1) on after a restart is a real one.
//   - One output per input, in order. commutator is the line the next
//     cell visits. m_axis_tdata holds while m_axis_tvalid is high and
//     unaccepted; TLAST is 0 and s_axis_tlast is ignored (no framing).
//
// AXI4-S: TDATA=cell (DATA_W bits, untouched) TVALID TREADY in and out.

`include "axi4s_types.vh"

module cti_deinterleaver #(
    parameter DATA_W   = 64,
    parameter MAX_ROWS = 1024,
    parameter RW       = 11,  // holds MAX_ROWS; MAX_ROWS <= 2^(RW-1)
    parameter MEM_AW   = 19   // holds MAX_ROWS (MAX_ROWS-1) / 2
) (
    input  wire              clk,
    input  wire              rst,  // synchronous, active-high

    input  wire [RW-1:0]     cfg_rows,
    output reg               cfg_rows_invalid,

    input  wire              restart_valid,
    output wire              restart_ready,
    input  wire [RW-1:0]     restart_row,
    output reg               restart_row_invalid,
    output reg  [RW-1:0]     commutator,

    `AXI4S_SLAVE(s_axis, DATA_W),
    `AXI4S_MASTER(m_axis, DATA_W)
);

    localparam MEM_DEPTH = MAX_ROWS * (MAX_ROWS - 1) / 2;
    localparam [RW-1:0] MAX_ROWS_R = MAX_ROWS;

    localparam [2:0] ST_INIT = 3'd0, ST_IDLE = 3'd1, ST_MEM = 3'd2, ST_HOLD = 3'd3;

    reg [RW-1:0]     rows;
    reg [2:0]        state;
    reg [MEM_AW-1:0] base;     // base(commutator)
    reg [RW-1:0]     j;        // INIT: line being cleared
    reg [RW-1:0]     target;   // INIT: restart row
    reg [MEM_AW-1:0] acc;      // INIT: base(j)

    reg [DATA_W-1:0] mem [0:MEM_DEPTH-1];
    reg [RW-1:0]     pos_mem [0:MAX_ROWS-1];
    reg [RW-1:0]     pos_q;
    reg [DATA_W-1:0] din;

    wire [RW-1:0]     len      = rows - 1'b1 - commutator;  // Nrows-1-k
    wire [RW-1:0]     len_j    = rows - 1'b1 - j;
    wire [RW-1:0]     pos_inc  = pos_q + 1'b1;
    wire [MEM_AW-1:0] mem_addr = base + {{(MEM_AW-RW){1'b0}}, pos_q};

    assign restart_ready = (state == ST_IDLE);

    always @(*) begin
        s_axis_tready = (state == ST_IDLE) && !restart_valid;
        m_axis_tlast  = 1'b0;
    end

    always @(posedge clk) begin
        if (rst) begin
            cfg_rows_invalid    <= (cfg_rows < 2) || (cfg_rows > MAX_ROWS_R);
            rows                <= ((cfg_rows < 2) || (cfg_rows > MAX_ROWS_R)) ?
                                   {{(RW-2){1'b0}}, 2'd2} : cfg_rows;
            restart_row_invalid <= 1'b0;
            commutator          <= {RW{1'b0}};
            state               <= ST_INIT;
            base                <= {MEM_AW{1'b0}};
            j                   <= {RW{1'b0}};
            target              <= {RW{1'b0}};
            acc                 <= {MEM_AW{1'b0}};
            pos_q               <= {RW{1'b0}};
            din                 <= {DATA_W{1'b0}};
            m_axis_tvalid       <= 1'b0;
            m_axis_tdata        <= {DATA_W{1'b0}};
        end else begin
            case (state)
                ST_INIT: begin
                    pos_mem[j[RW-2:0]] <= {RW{1'b0}};
                    if (j < target) begin
                        acc <= acc + {{(MEM_AW-RW){1'b0}}, len_j};
                    end
                    if (j == rows - 1'b1) begin
                        commutator <= target;
                        base       <= acc;  // j = Nrows-1 >= target: acc is base(target)
                        state      <= ST_IDLE;
                    end else begin
                        j <= j + 1'b1;
                    end
                end

                ST_IDLE: begin
                    if (restart_valid) begin
                        restart_row_invalid <= restart_row_invalid || (restart_row >= rows);
                        target <= (restart_row >= rows) ? {RW{1'b0}} : restart_row;
                        j      <= {RW{1'b0}};
                        acc    <= {MEM_AW{1'b0}};
                        state  <= ST_INIT;
                    end else if (s_axis_tvalid) begin
                        if (len == {RW{1'b0}}) begin
                            m_axis_tdata  <= s_axis_tdata;
                            m_axis_tvalid <= 1'b1;
                            state         <= ST_HOLD;
                        end else begin
                            din   <= s_axis_tdata;
                            pos_q <= pos_mem[commutator[RW-2:0]];
                            state <= ST_MEM;
                        end
                    end
                end

                ST_MEM: begin
                    m_axis_tdata        <= mem[mem_addr];
                    mem[mem_addr]       <= din;
                    pos_mem[commutator[RW-2:0]] <= (pos_inc == len) ? {RW{1'b0}} : pos_inc;
                    m_axis_tvalid       <= 1'b1;
                    state               <= ST_HOLD;
                end

                ST_HOLD: begin
                    if (m_axis_tready) begin
                        m_axis_tvalid <= 1'b0;
                        if (commutator == rows - 1'b1) begin
                            commutator <= {RW{1'b0}};
                            base       <= {MEM_AW{1'b0}};
                        end else begin
                            commutator <= commutator + 1'b1;
                            base       <= base + {{(MEM_AW-RW){1'b0}}, len};
                        end
                        state <= ST_IDLE;
                    end
                end

                default: state <= ST_IDLE;
            endcase
        end
    end

    wire unused_tlast = s_axis_tlast;

endmodule
