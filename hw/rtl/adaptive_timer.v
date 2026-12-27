`timescale 1ns / 1ps
`default_nettype none

module adaptive_timer #(
    parameter integer MIN_GREEN_MS   = 10_000,
    parameter integer MAX_GREEN_MS   = 30_000,
    parameter integer PER_VEHICLE_MS = 2_000,
    parameter integer CLEARANCE_S    = 4
) (
    input  wire         clk,
    input  wire         rst_n,
    input  wire         green_active,
    input  wire [3:0]   queue,
    input  wire         camera_ok,
    input  wire [7:0]   veh_valid,
    input  wire [127:0] veh_distance,
    input  wire [127:0] veh_speed,
    output reg  [15:0]  green_target_ms,
    output reg          gap_safe
);

    wire [16:0] demand_ms = MIN_GREEN_MS + queue * PER_VEHICLE_MS;

    wire [7:0] clear;

    genvar g;
    generate
        for (g = 0; g < 8; g = g + 1) begin : g_vehicle
            wire signed [15:0] speed  = veh_speed[16*g +: 16];
            wire        [18:0] travel = speed[14:0] * CLEARANCE_S;
            assign clear[g] = !veh_valid[g] || (speed <= 0) ||
                              ({3'd0, veh_distance[16*g +: 16]} > travel);
        end
    endgenerate

    // The green length is fixed when green starts, using the queue built up during red.
    always @(posedge clk) begin
        if (!rst_n) begin
            green_target_ms <= MIN_GREEN_MS;
            gap_safe        <= 1'b0;
        end else begin
            if (!green_active)
                green_target_ms <= (demand_ms > MAX_GREEN_MS) ? MAX_GREEN_MS : demand_ms[15:0];
            gap_safe <= camera_ok && (&clear);
        end
    end

endmodule

`default_nettype wire
