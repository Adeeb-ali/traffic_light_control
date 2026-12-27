`timescale 1ns / 1ps
`default_nettype none

// Track and box inputs must stay stable from start until done.
module sensor_fusion #(
    parameter integer IMAGE_CENTRE = 320,
    parameter integer MARGIN_PX    = 24,
    parameter integer RADAR_CONF   = 217,
    parameter integer COAST_CONF   = 128,
    parameter integer CONFIRM_CONF = 153,
    parameter integer MIN_BOX_CONF = 38,
    parameter integer NEAR_MM      = 3000
) (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        start,
    input  wire [15:0] focal_px,
    input  wire        mirror,
    input  wire        night,
    input  wire [2:0]  track_valid,
    input  wire [2:0]  track_coasting,
    input  wire [47:0] track_x,
    input  wire [47:0] track_y,
    input  wire [47:0] track_speed,
    input  wire [7:0]  box_valid,
    input  wire [87:0] box_left,
    input  wire [87:0] box_right,
    input  wire [63:0] box_conf,
    output reg  [5:0]  person_source,
    output reg  [8:0]  person_box,
    output reg  [47:0] person_distance,
    output reg  [47:0] person_speed,
    output reg  [23:0] person_conf,
    output reg  [7:0]  camera_only,
    output reg         done
);

    localparam [1:0] SRC_NONE  = 2'd0;
    localparam [1:0] SRC_FUSED = 2'd1;
    localparam [1:0] SRC_RADAR = 2'd2;

    localparam [3:0] S_IDLE   = 4'd0;
    localparam [3:0] S_LOAD   = 4'd1;
    localparam [3:0] S_MULT   = 4'd2;
    localparam [3:0] S_PREP   = 4'd3;
    localparam [3:0] S_ITER   = 4'd4;
    localparam [3:0] S_COLUMN = 4'd5;
    localparam [3:0] S_FETCH  = 4'd6;
    localparam [3:0] S_MATCH  = 4'd7;
    localparam [3:0] S_COMB   = 4'd8;
    localparam [3:0] S_ROUND  = 4'd9;
    localparam [3:0] S_STORE  = 4'd10;
    localparam [3:0] S_CAMERA = 4'd11;

    reg        [3:0]  state;
    reg        [1:0]  idx;
    reg        [3:0]  box_idx;
    reg        [4:0]  iter;
    reg        [7:0]  used;

    reg               valid;
    reg               coasting;
    reg signed [15:0] x;
    reg signed [15:0] y;
    reg signed [15:0] speed;

    wire [15:0] abs_x = x[15] ? -x : x;
    wire [15:0] abs_y = y[15] ? -y : y;

    reg [31:0] xx;
    reg [31:0] yy;
    reg [31:0] numerator;

    reg  [31:0] quotient;
    reg  [16:0] remainder;
    wire [16:0] rem_shift = {remainder[15:0], quotient[31]};
    wire        div_ge    = (rem_shift >= {1'b0, abs_y});

    reg  [31:0] radicand;
    reg  [15:0] root;
    reg  [17:0] root_rem;
    wire [17:0] root_shift = {root_rem[15:0], radicand[31:30]};
    wire [17:0] root_trial = {root, 2'b01};
    wire        root_ge    = (root_shift >= root_trial);

    reg               column_ok;
    reg signed [12:0] column;

    reg               cand_ok;
    reg signed [12:0] cand_left;
    reg signed [12:0] cand_right;
    reg        [7:0]  cand_conf;
    wire signed [14:0] centre_diff = (column <<< 1) - cand_left - cand_right;
    wire        [14:0] centre_dist = centre_diff[14] ? -centre_diff : centre_diff;

    reg        hit;
    reg [2:0]  hit_box;
    reg [14:0] hit_dist;
    reg [7:0]  hit_conf;

    wire [7:0]  radar_conf = coasting ? COAST_CONF : RADAR_CONF;
    reg  [16:0] miss_product;
    reg  [7:0]  fused_conf;
    wire [16:0] miss_biased = miss_product + 17'd128;
    wire [16:0] miss_scaled = (miss_biased + (miss_biased >> 8)) >> 8;

    wire fused_ok = hit && (fused_conf >= CONFIRM_CONF);
    wire radar_ok = night && !coasting && !y[15] && (abs_x <= abs_y) && (root <= NEAR_MM);

    integer i;

    always @(posedge clk) begin
        if (!rst_n) begin
            state           <= S_IDLE;
            idx             <= 2'd0;
            used            <= 8'd0;
            person_source   <= 6'd0;
            person_box      <= 9'd0;
            person_distance <= 48'd0;
            person_speed    <= 48'd0;
            person_conf     <= 24'd0;
            camera_only     <= 8'd0;
            done            <= 1'b0;
        end else begin
            done <= 1'b0;

            case (state)
                S_IDLE: begin
                    idx  <= 2'd0;
                    used <= 8'd0;
                    if (start)
                        state <= S_LOAD;
                end

                S_LOAD: begin
                    valid    <= track_valid[idx];
                    coasting <= track_coasting[idx];
                    x        <= track_x[16*idx +: 16];
                    y        <= track_y[16*idx +: 16];
                    speed    <= track_speed[16*idx +: 16];
                    hit      <= 1'b0;
                    hit_dist <= 15'h7FFF;
                    state    <= track_valid[idx] ? S_MULT : S_STORE;
                end

                S_MULT: begin
                    xx        <= abs_x * abs_x;
                    yy        <= abs_y * abs_y;
                    numerator <= abs_x * focal_px;
                    state     <= S_PREP;
                end

                S_PREP: begin
                    quotient  <= numerator;
                    remainder <= 17'd0;
                    radicand  <= xx + yy;
                    root      <= 16'd0;
                    root_rem  <= 18'd0;
                    iter      <= 5'd0;
                    state     <= S_ITER;
                end

                S_ITER: begin
                    quotient  <= {quotient[30:0], div_ge};
                    remainder <= div_ge ? rem_shift - {1'b0, abs_y} : rem_shift;
                    if (!iter[4]) begin
                        radicand <= {radicand[29:0], 2'b00};
                        root     <= {root[14:0], root_ge};
                        root_rem <= root_ge ? root_shift - root_trial : root_shift;
                    end
                    iter <= iter + 5'd1;
                    if (iter == 5'd31)
                        state <= S_COLUMN;
                end

                S_COLUMN: begin
                    column_ok <= (y > 0) && (quotient[31:11] == 21'd0);
                    column    <= (x[15] ^ mirror) ? IMAGE_CENTRE - $signed({2'b00, quotient[10:0]})
                                                  : IMAGE_CENTRE + $signed({2'b00, quotient[10:0]});
                    box_idx   <= 4'd0;
                    state     <= S_FETCH;
                end

                S_FETCH: begin
                    cand_ok    <= box_valid[box_idx[2:0]] && !used[box_idx[2:0]] &&
                                  (box_conf[8*box_idx[2:0] +: 8] >= MIN_BOX_CONF);
                    cand_left  <= {2'b00, box_left[11*box_idx[2:0] +: 11]};
                    cand_right <= {2'b00, box_right[11*box_idx[2:0] +: 11]};
                    cand_conf  <= box_conf[8*box_idx[2:0] +: 8];
                    state      <= S_MATCH;
                end

                S_MATCH: begin
                    if (column_ok && cand_ok && (column + MARGIN_PX >= cand_left) &&
                        (column <= cand_right + MARGIN_PX) && (centre_dist < hit_dist)) begin
                        hit      <= 1'b1;
                        hit_box  <= box_idx[2:0];
                        hit_dist <= centre_dist;
                        hit_conf <= cand_conf;
                    end
                    box_idx <= box_idx + 4'd1;
                    state   <= (box_idx == 4'd7) ? S_COMB : S_FETCH;
                end

                S_COMB: begin
                    miss_product <= (8'd255 - hit_conf) * (8'd255 - radar_conf);
                    state        <= S_ROUND;
                end

                S_ROUND: begin
                    fused_conf <= 8'd255 - miss_scaled[7:0];
                    state      <= S_STORE;
                end

                S_STORE: begin
                    person_source[2*idx +: 2]     <= SRC_NONE;
                    person_box[3*idx +: 3]        <= 3'd0;
                    person_distance[16*idx +: 16] <= 16'd0;
                    person_speed[16*idx +: 16]    <= 16'd0;
                    person_conf[8*idx +: 8]       <= 8'd0;
                    if (valid && (fused_ok || radar_ok)) begin
                        person_source[2*idx +: 2]     <= fused_ok ? SRC_FUSED : SRC_RADAR;
                        person_box[3*idx +: 3]        <= fused_ok ? hit_box : 3'd0;
                        person_distance[16*idx +: 16] <= root;
                        person_speed[16*idx +: 16]    <= speed;
                        person_conf[8*idx +: 8]       <= fused_ok ? fused_conf : radar_conf;
                    end
                    if (valid && fused_ok)
                        used[hit_box] <= 1'b1;
                    idx   <= idx + 2'd1;
                    state <= (idx == 2'd2) ? S_CAMERA : S_LOAD;
                end

                S_CAMERA: begin
                    for (i = 0; i < 8; i = i + 1)
                        camera_only[i] <= box_valid[i] && !used[i] &&
                                          (box_conf[8*i +: 8] >= CONFIRM_CONF);
                    done  <= 1'b1;
                    state <= S_IDLE;
                end

                default: state <= S_IDLE;
            endcase
        end
    end

endmodule

`default_nettype wire
