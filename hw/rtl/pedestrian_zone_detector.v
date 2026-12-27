`timescale 1ns / 1ps
`default_nettype none

// Zone rectangles are {y_max, y_min, x_max, x_min}, signed 16-bit mm, inclusive.
module pedestrian_zone_detector #(
    parameter integer NEAR_MM = 3000
) (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        start,
    input  wire [63:0] waiting_rect,
    input  wire [63:0] crossing_rect,
    input  wire [2:0]  track_valid,
    input  wire [47:0] track_x,
    input  wire [47:0] track_y,
    input  wire [47:0] track_speed,
    output reg  [2:0]  waiting,
    output reg  [2:0]  crossing,
    output reg  [2:0]  approaching,
    output reg         done
);

    localparam integer REACH_W   = $clog2(NEAR_MM + 1);
    localparam integer FULL_CMS  = (NEAR_MM + 29) / 30;

    localparam [2:0] S_IDLE   = 3'd0;
    localparam [2:0] S_LOAD   = 3'd1;
    localparam [2:0] S_REACH  = 3'd2;
    localparam [2:0] S_SQUARE = 3'd3;
    localparam [2:0] S_STORE  = 3'd4;

    reg        [2:0]         state;
    reg        [1:0]         idx;
    reg                      valid;
    reg signed [15:0]        x;
    reg signed [15:0]        y;
    reg signed [15:0]        speed;
    reg        [REACH_W-1:0] reach;
    reg signed [31:0]        xx;
    reg signed [31:0]        yy;
    reg        [31:0]        reach_sq;

    wire [16:0] closing = -{speed[15], speed};
    wire [32:0] dist_sq = {1'b0, xx} + {1'b0, yy};

    function in_rect;
        input signed [15:0] px;
        input signed [15:0] py;
        input        [63:0] rect;
        in_rect = (px >= $signed(rect[15:0]))  && (px <= $signed(rect[31:16])) &&
                 (py >= $signed(rect[47:32])) && (py <= $signed(rect[63:48]));
    endfunction

    always @(posedge clk) begin
        if (!rst_n) begin
            state       <= S_IDLE;
            idx         <= 2'd0;
            valid       <= 1'b0;
            x           <= 16'sd0;
            y           <= 16'sd0;
            speed       <= 16'sd0;
            reach       <= {REACH_W{1'b0}};
            xx          <= 32'sd0;
            yy          <= 32'sd0;
            reach_sq    <= 32'd0;
            waiting     <= 3'd0;
            crossing    <= 3'd0;
            approaching <= 3'd0;
            done        <= 1'b0;
        end else begin
            done <= 1'b0;

            case (state)
                S_IDLE: begin
                    idx <= 2'd0;
                    if (start)
                        state <= S_LOAD;
                end

                S_LOAD: begin
                    valid <= track_valid[idx];
                    x     <= track_x[16*idx +: 16];
                    y     <= track_y[16*idx +: 16];
                    speed <= track_speed[16*idx +: 16];
                    state <= S_REACH;
                end

                S_REACH: begin
                    if (!speed[15])
                        reach <= {REACH_W{1'b0}};
                    else if (closing >= FULL_CMS)
                        reach <= NEAR_MM;
                    else
                        reach <= closing * 30;
                    state <= S_SQUARE;
                end

                S_SQUARE: begin
                    xx       <= x * x;
                    yy       <= y * y;
                    reach_sq <= reach * reach;
                    state    <= S_STORE;
                end

                S_STORE: begin
                    waiting[idx]     <= valid && in_rect(x, y, waiting_rect);
                    crossing[idx]    <= valid && in_rect(x, y, crossing_rect);
                    approaching[idx] <= valid && speed[15] && (dist_sq <= {1'b0, reach_sq});
                    idx              <= idx + 2'd1;
                    done             <= (idx == 2'd2);
                    state            <= (idx == 2'd2) ? S_IDLE : S_LOAD;
                end

                default: state <= S_IDLE;
            endcase
        end
    end

endmodule

`default_nettype wire
