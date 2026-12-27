`timescale 1ns / 1ps
`default_nettype none

module radar_selftest #(
    parameter integer CLK_HZ     = 50_000_000,
    parameter integer NUM_EVENTS = 1,
    parameter integer NUM_FRAMES = 1,
    parameter integer NUM_ERRORS = 0
) (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        corrupt,
    output reg  [31:0] frames_ok,
    output reg  [31:0] frames_bad,
    output reg  [31:0] passes,
    output reg  [15:0] passes_bad
);

    localparam integer GAP_CLKS = CLK_HZ / 1000 + CLK_HZ / 5000;
    localparam integer GAP_W    = $clog2(GAP_CLKS + 1);
    localparam integer EV_W     = $clog2(NUM_EVENTS + 1);
    localparam integer FR_W     = $clog2(NUM_FRAMES + 1);

    localparam [1:0] S_FETCH = 2'd0;
    localparam [1:0] S_ISSUE = 2'd1;
    localparam [1:0] S_WAIT  = 2'd2;
    localparam [1:0] S_CHECK = 2'd3;

    (* rom_style = "block" *) reg [9:0]   stimulus [0:NUM_EVENTS-1];
    (* rom_style = "block" *) reg [194:0] expected [0:NUM_FRAMES-1];

    initial begin
        $readmemh("selftest_stimulus.mem", stimulus);
        $readmemh("selftest_expected.mem", expected);
    end

    reg  [1:0]       state;
    reg  [EV_W-1:0]  ev_idx;
    reg  [9:0]       event_q;
    reg  [GAP_W-1:0] gap_cnt;
    reg              tx_start;
    wire             tx_busy;
    wire             line;

    reg  [FR_W-1:0]  fr_idx;
    reg  [194:0]     expected_q;
    reg  [15:0]      errors_seen;

    wire [2:0]       target_valid;
    wire [47:0]      target_x;
    wire [47:0]      target_y;
    wire [47:0]      target_speed;
    wire [47:0]      target_res;
    wire             frame_valid;
    wire [15:0]      error_count;
    wire [15:0]      new_errors = error_count - errors_seen;

    wire [194:0] actual = {target_valid, target_res, target_speed, target_y,
                           target_x[47:1], target_x[0] ^ corrupt};
    wire         frame_ok = (fr_idx < NUM_FRAMES) && (actual == expected_q);

    uart_tx #(.CLK_HZ (CLK_HZ)) u_uart_tx (
        .clk      (clk),
        .rst_n    (rst_n),
        .data     (event_q[7:0]),
        .stop_bit (!event_q[8]),
        .start    (tx_start),
        .txd      (line),
        .busy     (tx_busy)
    );

    radar_frontend #(.CLK_HZ (CLK_HZ)) u_radar_frontend (
        .clk          (clk),
        .rst_n        (rst_n),
        .radar_rxd    (line),
        .target_valid (target_valid),
        .target_x     (target_x),
        .target_y     (target_y),
        .target_speed (target_speed),
        .target_res   (target_res),
        .frame_valid  (frame_valid),
        .frame_count  (),
        .error_count  (error_count)
    );

    always @(posedge clk) begin
        event_q    <= stimulus[ev_idx];
        expected_q <= expected[fr_idx];
    end

    always @(posedge clk) begin
        if (!rst_n) begin
            state       <= S_FETCH;
            ev_idx      <= {EV_W{1'b0}};
            gap_cnt     <= {GAP_W{1'b0}};
            tx_start    <= 1'b0;
            errors_seen <= 16'd0;
            passes      <= 32'd0;
            passes_bad  <= 16'd0;
        end else begin
            tx_start <= 1'b0;
            case (state)
                S_FETCH: state <= S_ISSUE;

                S_ISSUE: begin
                    tx_start <= !event_q[9];
                    gap_cnt  <= event_q[9] ? GAP_CLKS : 2;
                    state    <= S_WAIT;
                end

                S_WAIT: begin
                    if (gap_cnt != 0) begin
                        gap_cnt <= gap_cnt - 1'b1;
                    end else if (!tx_busy) begin
                        if (ev_idx == NUM_EVENTS - 1) begin
                            state <= S_CHECK;
                        end else begin
                            ev_idx <= ev_idx + 1'b1;
                            state  <= S_FETCH;
                        end
                    end
                end

                S_CHECK: begin
                    ev_idx      <= {EV_W{1'b0}};
                    errors_seen <= error_count;
                    passes      <= passes + 32'd1;
                    if (fr_idx != NUM_FRAMES || new_errors != NUM_ERRORS)
                        passes_bad <= passes_bad + 16'd1;
                    state <= S_FETCH;
                end
            endcase
        end
    end

    always @(posedge clk) begin
        if (!rst_n) begin
            fr_idx     <= {FR_W{1'b0}};
            frames_ok  <= 32'd0;
            frames_bad <= 32'd0;
        end else if (state == S_CHECK) begin
            fr_idx <= {FR_W{1'b0}};
        end else if (frame_valid) begin
            if (fr_idx < NUM_FRAMES)
                fr_idx <= fr_idx + 1'b1;
            if (frame_ok)
                frames_ok  <= frames_ok + 32'd1;
            else
                frames_bad <= frames_bad + 32'd1;
        end
    end

endmodule

`default_nettype wire
