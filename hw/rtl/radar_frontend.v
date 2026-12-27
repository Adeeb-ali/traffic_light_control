`timescale 1ns / 1ps
`default_nettype none

module radar_frontend #(
    parameter integer CLK_HZ       = 100_000_000,
    parameter integer BAUD         = 256_000,
    parameter integer TIMEOUT_CLKS = CLK_HZ / 1000
) (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        radar_rxd,
    output wire [2:0]  target_valid,
    output wire [47:0] target_x,
    output wire [47:0] target_y,
    output wire [47:0] target_speed,
    output wire [47:0] target_res,
    output wire        frame_valid,
    output wire [31:0] frame_count,
    output wire [15:0] error_count
);

    wire [7:0] rx_data;
    wire       rx_valid;
    wire       rx_err;

    uart_rx #(
        .CLK_HZ (CLK_HZ),
        .BAUD   (BAUD)
    ) u_uart_rx (
        .clk       (clk),
        .rst_n     (rst_n),
        .rxd       (radar_rxd),
        .data      (rx_data),
        .valid     (rx_valid),
        .frame_err (rx_err)
    );

    radar_parser #(
        .TIMEOUT_CLKS (TIMEOUT_CLKS)
    ) u_radar_parser (
        .clk          (clk),
        .rst_n        (rst_n),
        .rx_data      (rx_data),
        .rx_valid     (rx_valid),
        .rx_err       (rx_err),
        .target_valid (target_valid),
        .target_x     (target_x),
        .target_y     (target_y),
        .target_speed (target_speed),
        .target_res   (target_res),
        .frame_valid  (frame_valid),
        .frame_count  (frame_count),
        .error_count  (error_count)
    );

endmodule

`default_nettype wire
