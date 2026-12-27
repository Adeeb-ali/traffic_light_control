`timescale 1ns / 1ps
`default_nettype none

// Sources start as failed and must stay healthy for RECOVER_MS to clear a fault.
module system_monitor #(
    parameter integer RADAR_TIMEOUT_MS  = 500,
    parameter integer CAMERA_TIMEOUT_MS = 500,
    parameter integer ARM_TIMEOUT_MS    = 1000,
    parameter integer RECOVER_MS        = 2000
) (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        tick_ms,
    input  wire        radar_frame,
    input  wire        camera_frame,
    input  wire        arm_heartbeat,
    input  wire        interlock_fault,
    output wire [3:0]  fault_code,
    output wire        sensor_fault,
    output reg  [15:0] fault_count
);

    wire [2:0] events = {arm_heartbeat, camera_frame, radar_frame};
    reg  [2:0] failed;
    reg  [3:0] fault_q;

    assign fault_code   = {interlock_fault, failed};
    assign sensor_fault = |failed;

    genvar g;
    generate
        for (g = 0; g < 3; g = g + 1) begin : g_watchdog
            localparam integer TIMEOUT = (g == 0) ? RADAR_TIMEOUT_MS :
                                         (g == 1) ? CAMERA_TIMEOUT_MS : ARM_TIMEOUT_MS;

            reg [15:0] silent;
            reg [15:0] healthy;
            wire       expired = (silent >= TIMEOUT);

            always @(posedge clk) begin
                if (!rst_n) begin
                    silent    <= TIMEOUT;
                    healthy   <= 16'd0;
                    failed[g] <= 1'b1;
                end else begin
                    if (events[g])
                        silent <= 16'd0;
                    else if (tick_ms && !expired)
                        silent <= silent + 16'd1;

                    if (expired) begin
                        healthy   <= 16'd0;
                        failed[g] <= 1'b1;
                    end else if (failed[g] && tick_ms) begin
                        healthy <= healthy + 16'd1;
                        if (healthy == RECOVER_MS - 1)
                            failed[g] <= 1'b0;
                    end else if (!failed[g]) begin
                        healthy <= 16'd0;
                    end
                end
            end
        end
    endgenerate

    always @(posedge clk) begin
        if (!rst_n) begin
            fault_q     <= 4'b0111;
            fault_count <= 16'd0;
        end else begin
            fault_q <= fault_code;
            if (|(fault_code & ~fault_q) && !(&fault_count))
                fault_count <= fault_count + 16'd1;
        end
    end

endmodule

`default_nettype wire
