`timescale 1ns / 1ps
`default_nettype none

module kv260_selftest_top #(
    parameter integer NUM_EVENTS = 1,
    parameter integer NUM_FRAMES = 1,
    parameter integer NUM_ERRORS = 0
) (
    output wire fan_en_b
);

    wire       clk_raw;
    wire       clk;
    reg  [7:0] por = 8'd0;
    reg  [4:0] ctrl_meta;
    reg  [4:0] ctrl;
    wire [4:0] ctrl_vio;
    reg        rst_n = 1'b0;

    wire [31:0] frames_ok, frames_bad, passes, ms_count, walk_count;
    wire [15:0] passes_bad, conflicts, bad_steps;
    wire [5:0]  lamps;
    wire [2:0]  phase, mode;
    wire        interlock_fault;

    assign fan_en_b = 1'b0;

    STARTUPE3 u_startup (
        .CFGCLK    (),
        .CFGMCLK   (clk_raw),
        .DI        (),
        .EOS       (),
        .PREQ      (),
        .DO        (4'd0),
        .DTS       (4'hF),
        .FCSBO     (1'b1),
        .FCSBTS    (1'b1),
        .GSR       (1'b0),
        .GTS       (1'b0),
        .KEYCLEARB (1'b1),
        .PACK      (1'b0),
        .USRCCLKO  (1'b0),
        .USRCCLKTS (1'b1),
        .USRDONEO  (1'b1),
        .USRDONETS (1'b1)
    );

    BUFG u_bufg (.I (clk_raw), .O (clk));

    always @(posedge clk) begin
        ctrl_meta <= ctrl_vio;
        ctrl      <= ctrl_meta;
        if (!(&por))
            por <= por + 8'd1;
        rst_n <= (&por) && !ctrl[0];
    end

    radar_selftest #(
        .NUM_EVENTS (NUM_EVENTS),
        .NUM_FRAMES (NUM_FRAMES),
        .NUM_ERRORS (NUM_ERRORS)
    ) u_radar (
        .clk        (clk),
        .rst_n      (rst_n),
        .corrupt    (ctrl[4]),
        .frames_ok  (frames_ok),
        .frames_bad (frames_bad),
        .passes     (passes),
        .passes_bad (passes_bad)
    );

    traffic_selftest u_traffic (
        .clk             (clk),
        .rst_n           (rst_n),
        .fast            (ctrl[1]),
        .inject          (ctrl[2]),
        .fault_reset     (ctrl[3]),
        .lamps           (lamps),
        .phase           (phase),
        .mode            (mode),
        .interlock_fault (interlock_fault),
        .ms_count        (ms_count),
        .walk_count      (walk_count),
        .conflicts       (conflicts),
        .bad_steps       (bad_steps)
    );

    vio_selftest u_vio (
        .clk        (clk),
        .probe_in0  (frames_ok),
        .probe_in1  (frames_bad),
        .probe_in2  (passes),
        .probe_in3  (passes_bad),
        .probe_in4  (ms_count),
        .probe_in5  (walk_count),
        .probe_in6  (conflicts),
        .probe_in7  (bad_steps),
        .probe_in8  ({interlock_fault, mode, phase, lamps}),
        .probe_out0 (ctrl_vio)
    );

endmodule

`default_nettype wire
