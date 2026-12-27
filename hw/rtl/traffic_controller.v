`timescale 1ns / 1ps
`default_nettype none

module traffic_controller #(
    parameter integer MIN_GREEN_MS  = 10_000,
    parameter integer MAX_GREEN_MS  = 30_000,
    parameter integer YELLOW_MS     = 3_000,
    parameter integer ALL_RED_MS    = 1_000,
    parameter integer MIN_WALK_MS   = 7_000,
    parameter integer MAX_WALK_MS   = 20_000,
    parameter integer CLEAR_MS      = 4_000,
    parameter integer FLASH_HALF_MS = 500
) (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        tick_ms,
    input  wire        ped_request,
    input  wire        ped_on_crossing,
    input  wire        vehicle_present,
    input  wire [1:0]  traffic_level,
    input  wire        gap_safe,
    input  wire [15:0] green_target_ms,
    input  wire        night,
    input  wire        sensor_fault,
    input  wire        fault_reset,
    output wire [5:0]  lamps,
    output wire [2:0]  phase,
    output wire [2:0]  mode,
    output wire        ped_pending,
    output wire        interlock_fault
);

    wire [5:0] lamps_req;

    traffic_state_machine #(
        .MIN_GREEN_MS (MIN_GREEN_MS),
        .MAX_GREEN_MS (MAX_GREEN_MS),
        .YELLOW_MS    (YELLOW_MS),
        .ALL_RED_MS   (ALL_RED_MS),
        .MIN_WALK_MS  (MIN_WALK_MS),
        .MAX_WALK_MS  (MAX_WALK_MS),
        .CLEAR_MS     (CLEAR_MS)
    ) u_state_machine (
        .clk             (clk),
        .rst_n           (rst_n),
        .tick_ms         (tick_ms),
        .ped_request     (ped_request),
        .ped_on_crossing (ped_on_crossing),
        .vehicle_present (vehicle_present),
        .traffic_level   (traffic_level),
        .gap_safe        (gap_safe),
        .green_target_ms (green_target_ms),
        .night           (night),
        .sensor_fault    (sensor_fault),
        .interlock_fault (interlock_fault),
        .lamps           (lamps_req),
        .phase           (phase),
        .mode            (mode),
        .ped_pending     (ped_pending)
    );

    safety_interlock #(
        .MIN_GREEN_MS   (MIN_GREEN_MS),
        .MIN_YELLOW_MS  (YELLOW_MS),
        .MIN_ALL_RED_MS (ALL_RED_MS),
        .MIN_WALK_MS    (MIN_WALK_MS),
        .MIN_CLEAR_MS   (CLEAR_MS),
        .FLASH_HALF_MS  (FLASH_HALF_MS)
    ) u_interlock (
        .clk         (clk),
        .rst_n       (rst_n),
        .tick_ms     (tick_ms),
        .fault_reset (fault_reset),
        .lamps_in    (lamps_req),
        .lamps_out   (lamps),
        .fault       (interlock_fault)
    );

endmodule

`default_nettype wire
