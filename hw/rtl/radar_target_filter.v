`timescale 1ns / 1ps
`default_nettype none

// Tracks radar targets across frames and confirms only those that really move:
// the reported speed must agree with the change in position.
// Target inputs must stay stable for 12 clocks after frame_valid.
module radar_target_filter #(
    parameter integer MAX_RANGE_MM  = 6000,
    parameter integer TAN_FOV_Q10   = 1773,
    parameter integer GATE_MM       = 600,
    parameter integer MIN_SPEED_CMS = 16,
    parameter integer MIN_AGE       = 5,
    parameter integer MIN_HITS      = 3,
    parameter integer MAX_HITS      = 6,
    parameter integer FROZEN_MAX    = 11,
    parameter integer LOST_MAX      = 11
) (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        frame_valid,
    input  wire [2:0]  target_valid,
    input  wire [47:0] target_x,
    input  wire [47:0] target_y,
    input  wire [47:0] target_speed,
    output reg  [2:0]  track_valid,
    output reg  [2:0]  track_coasting,
    output reg  [47:0] track_x,
    output reg  [47:0] track_y,
    output reg  [47:0] track_speed,
    output reg         update
);

    localparam [2:0] S_IDLE    = 3'd0;
    localparam [2:0] S_LOAD    = 3'd1;
    localparam [2:0] S_COMPARE = 3'd2;
    localparam [2:0] S_ASSIGN  = 3'd3;
    localparam [2:0] S_AGE     = 3'd4;
    localparam [2:0] S_OUTPUT  = 3'd5;

    reg [2:0] state;
    reg [1:0] slot;

    reg        [2:0]  active;
    reg        [2:0]  matched;
    reg signed [15:0] pos_x  [0:2];
    reg signed [15:0] pos_y  [0:2];
    reg signed [15:0] speed  [0:2];
    reg        [3:0]  age    [0:2];
    reg        [3:0]  hits   [0:2];
    reg        [3:0]  frozen [0:2];
    reg        [3:0]  lost   [0:2];

    reg signed [15:0] meas_x;
    reg signed [15:0] meas_y;
    reg signed [15:0] meas_speed;
    reg               meas_valid;
    reg               meas_ok;
    reg               meas_moving;
    reg        [17:0] distance [0:2];
    reg        [2:0]  in_gate;

    function [16:0] abs17;
        input signed [16:0] value;
        abs17 = value[16] ? -value : value;
    endfunction

    wire [16:0] abs_x     = abs17({meas_x[15], meas_x});
    wire [16:0] abs_speed = abs17({meas_speed[15], meas_speed});
    wire [27:0] fov_lhs   = {1'b0, abs_x, 10'd0};
    wire [27:0] fov_rhs   = meas_y[14:0] * TAN_FOV_Q10;

    wire [16:0] dx [0:2];
    wire [16:0] dy [0:2];

    genvar g;
    generate
        for (g = 0; g < 3; g = g + 1) begin : g_delta
            assign dx[g] = abs17({meas_x[15], meas_x} - {pos_x[g][15], pos_x[g]});
            assign dy[g] = abs17({meas_y[15], meas_y} - {pos_y[g][15], pos_y[g]});
        end
    endgenerate

    reg        hit;
    reg        create;
    reg [1:0]  sel;
    reg [17:0] best;
    reg [3:0]  frozen_next;
    integer    i;

    wire displaced = ({best, 2'b00} >= {3'd0, abs_speed});

    always @(*) begin
        hit  = 1'b0;
        sel  = 2'd0;
        best = 18'h3FFFF;
        for (i = 0; i < 3; i = i + 1) begin
            if (in_gate[i] && distance[i] < best) begin
                hit  = 1'b1;
                sel  = i[1:0];
                best = distance[i];
            end
        end

        create = !hit && !(&active);
        if (create)
            sel = !active[0] ? 2'd0 : !active[1] ? 2'd1 : 2'd2;

        if (best != 18'd0)
            frozen_next = 4'd0;
        else if (frozen[sel] == FROZEN_MAX)
            frozen_next = FROZEN_MAX;
        else
            frozen_next = frozen[sel] + 4'd1;
    end

    always @(posedge clk) begin
        if (!rst_n) begin
            state          <= S_IDLE;
            slot           <= 2'd0;
            active         <= 3'd0;
            matched        <= 3'd0;
            meas_x         <= 16'sd0;
            meas_y         <= 16'sd0;
            meas_speed     <= 16'sd0;
            meas_valid     <= 1'b0;
            meas_ok        <= 1'b0;
            meas_moving    <= 1'b0;
            in_gate        <= 3'd0;
            track_valid    <= 3'd0;
            track_coasting <= 3'd0;
            track_x        <= 48'd0;
            track_y        <= 48'd0;
            track_speed    <= 48'd0;
            update         <= 1'b0;
            for (i = 0; i < 3; i = i + 1) begin
                pos_x[i]    <= 16'sd0;
                pos_y[i]    <= 16'sd0;
                speed[i]    <= 16'sd0;
                age[i]      <= 4'd0;
                hits[i]     <= 4'd0;
                frozen[i]   <= 4'd0;
                lost[i]     <= 4'd0;
                distance[i] <= 18'd0;
            end
        end else begin
            update <= 1'b0;

            case (state)
                S_IDLE: begin
                    slot    <= 2'd0;
                    matched <= 3'd0;
                    if (frame_valid)
                        state <= S_LOAD;
                end

                S_LOAD: begin
                    meas_x     <= target_x[16*slot +: 16];
                    meas_y     <= target_y[16*slot +: 16];
                    meas_speed <= target_speed[16*slot +: 16];
                    meas_valid <= target_valid[slot];
                    state      <= S_COMPARE;
                end

                S_COMPARE: begin
                    meas_ok     <= meas_valid && (meas_y > 0) && (meas_y <= MAX_RANGE_MM) &&
                                   (fov_lhs <= fov_rhs);
                    meas_moving <= (abs_speed >= MIN_SPEED_CMS);
                    for (i = 0; i < 3; i = i + 1) begin
                        distance[i] <= dx[i] + dy[i];
                        in_gate[i]  <= active[i] && !matched[i] &&
                                       (dx[i] <= GATE_MM) && (dy[i] <= GATE_MM);
                    end
                    state <= S_ASSIGN;
                end

                S_ASSIGN: begin
                    if (meas_ok && (hit || create)) begin
                        active[sel]  <= 1'b1;
                        matched[sel] <= 1'b1;
                        pos_x[sel]   <= meas_x;
                        pos_y[sel]   <= meas_y;
                        speed[sel]   <= meas_speed;
                        lost[sel]    <= 4'd0;
                        if (create) begin
                            age[sel]    <= 4'd1;
                            hits[sel]   <= 4'd0;
                            frozen[sel] <= 4'd0;
                        end else begin
                            frozen[sel] <= frozen_next;
                            if (age[sel] < MIN_AGE)
                                age[sel] <= age[sel] + 4'd1;
                            if (frozen_next == FROZEN_MAX)
                                hits[sel] <= 4'd0;
                            else if (meas_moving && displaced && hits[sel] < MAX_HITS)
                                hits[sel] <= hits[sel] + 4'd1;
                            else if (meas_moving && !displaced && hits[sel] != 4'd0)
                                hits[sel] <= hits[sel] - 4'd1;
                        end
                    end
                    slot  <= slot + 2'd1;
                    state <= (slot == 2'd2) ? S_AGE : S_LOAD;
                end

                S_AGE: begin
                    for (i = 0; i < 3; i = i + 1) begin
                        if (active[i] && !matched[i]) begin
                            lost[i] <= lost[i] + 4'd1;
                            if (lost[i] == LOST_MAX - 1)
                                active[i] <= 1'b0;
                        end
                    end
                    state <= S_OUTPUT;
                end

                S_OUTPUT: begin
                    for (i = 0; i < 3; i = i + 1) begin
                        if (active[i] && age[i] >= MIN_AGE && hits[i] >= MIN_HITS) begin
                            track_valid[i]          <= 1'b1;
                            track_coasting[i]       <= (lost[i] != 4'd0);
                            track_x[16*i +: 16]     <= pos_x[i];
                            track_y[16*i +: 16]     <= pos_y[i];
                            track_speed[16*i +: 16] <= speed[i];
                        end else begin
                            track_valid[i]          <= 1'b0;
                            track_coasting[i]       <= 1'b0;
                            track_x[16*i +: 16]     <= 16'd0;
                            track_y[16*i +: 16]     <= 16'd0;
                            track_speed[16*i +: 16] <= 16'd0;
                        end
                    end
                    update <= 1'b1;
                    state  <= S_IDLE;
                end

                default: state <= S_IDLE;
            endcase
        end
    end

endmodule

`default_nettype wire
