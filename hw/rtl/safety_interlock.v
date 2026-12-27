`timescale 1ns / 1ps
`default_nettype none

// Independent output guard: a violating lamp pattern never reaches lamps_out.
module safety_interlock #(
    parameter integer MIN_GREEN_MS   = 10_000,
    parameter integer MIN_YELLOW_MS  = 3_000,
    parameter integer MIN_ALL_RED_MS = 1_000,
    parameter integer MIN_WALK_MS    = 7_000,
    parameter integer MIN_CLEAR_MS   = 4_000,
    parameter integer FLASH_HALF_MS  = 500
) (
    input  wire       clk,
    input  wire       rst_n,
    input  wire       tick_ms,
    input  wire       fault_reset,
    input  wire [5:0] lamps_in,
    output reg  [5:0] lamps_out,
    output reg        fault
);

    localparam [2:0] S_GREEN       = 3'd0;
    localparam [2:0] S_YELLOW      = 3'd1;
    localparam [2:0] S_RED_TO_WALK = 3'd2;
    localparam [2:0] S_WALK        = 3'd3;
    localparam [2:0] S_CLEAR       = 3'd4;
    localparam [2:0] S_RED_TO_VEH  = 3'd5;

    localparam [5:0] ALL_RED = 6'b100_001;
    localparam [5:0] DARK    = 6'b000_000;

    reg [2:0]  state;
    reg [15:0] held;
    reg [15:0] flash_cnt;
    reg        flash_on;

    reg [5:0]  hold_lamps;
    reg [5:0]  next_lamps;
    reg [2:0]  next_state;
    reg [15:0] min_held;

    always @(*) begin
        case (state)
            S_GREEN: begin
                hold_lamps = 6'b001_001;
                next_lamps = 6'b010_001;
                next_state = S_YELLOW;
                min_held   = MIN_GREEN_MS;
            end
            S_YELLOW: begin
                hold_lamps = 6'b010_001;
                next_lamps = 6'b100_001;
                next_state = S_RED_TO_WALK;
                min_held   = MIN_YELLOW_MS;
            end
            S_RED_TO_WALK: begin
                hold_lamps = 6'b100_001;
                next_lamps = 6'b100_100;
                next_state = S_WALK;
                min_held   = MIN_ALL_RED_MS;
            end
            S_WALK: begin
                hold_lamps = 6'b100_100;
                next_lamps = 6'b100_010;
                next_state = S_CLEAR;
                min_held   = MIN_WALK_MS;
            end
            S_CLEAR: begin
                hold_lamps = 6'b100_010;
                next_lamps = 6'b100_001;
                next_state = S_RED_TO_VEH;
                min_held   = MIN_CLEAR_MS;
            end
            default: begin
                hold_lamps = 6'b100_001;
                next_lamps = 6'b001_001;
                next_state = S_GREEN;
                min_held   = MIN_ALL_RED_MS;
            end
        endcase
    end

    wire holding   = (lamps_in == hold_lamps);
    wire advancing = (lamps_in == next_lamps) && (held >= min_held);
    wire violation = !holding && !advancing;

    always @(posedge clk) begin
        if (!rst_n) begin
            state <= S_RED_TO_VEH;
            held  <= 16'd0;
            fault <= 1'b0;
        end else if (fault) begin
            state <= S_RED_TO_VEH;
            held  <= 16'd0;
            fault <= !(fault_reset && lamps_in == ALL_RED);
        end else if (violation) begin
            fault <= 1'b1;
        end else if (advancing) begin
            state <= next_state;
            held  <= {15'd0, tick_ms};
        end else if (tick_ms && !(&held)) begin
            held  <= held + 16'd1;
        end
    end

    always @(posedge clk) begin
        if (!rst_n || !fault) begin
            flash_cnt <= 16'd0;
            flash_on  <= 1'b1;
        end else if (tick_ms) begin
            if (flash_cnt == FLASH_HALF_MS - 1) begin
                flash_cnt <= 16'd0;
                flash_on  <= !flash_on;
            end else begin
                flash_cnt <= flash_cnt + 16'd1;
            end
        end
    end

    always @(posedge clk) begin
        if (!rst_n)
            lamps_out <= ALL_RED;
        else if (fault)
            lamps_out <= flash_on ? ALL_RED : DARK;
        else if (violation)
            lamps_out <= ALL_RED;
        else
            lamps_out <= lamps_in;
    end

endmodule

`default_nettype wire
