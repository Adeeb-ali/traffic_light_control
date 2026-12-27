`timescale 1ns / 1ps
`default_nettype none

// Vehicle distance is mm to the stop line, speed is mm/s toward it (signed).
module vehicle_density_estimator #(
    parameter integer ZONE_MM     = 3000,
    parameter integer STOPPED_MMS = 100,
    parameter integer HOLD_MS     = 2000
) (
    input  wire         clk,
    input  wire         rst_n,
    input  wire         tick_ms,
    input  wire [7:0]   veh_valid,
    input  wire [127:0] veh_distance,
    input  wire [127:0] veh_speed,
    output reg  [3:0]   veh_count,
    output reg  [3:0]   queue,
    output reg          vehicle_present,
    output reg  [1:0]   traffic_level
);

    localparam integer HOLD_W = $clog2(HOLD_MS + 1);

    reg [7:0]        in_zone;
    reg [7:0]        stopped;
    reg [3:0]        count_sum;
    reg [3:0]        queue_sum;
    reg [1:0]        candidate;
    reg [1:0]        candidate_q;
    reg [HOLD_W-1:0] held;
    integer          i;

    always @(*) begin
        count_sum = 4'd0;
        queue_sum = 4'd0;
        for (i = 0; i < 8; i = i + 1) begin
            count_sum = count_sum + {3'd0, in_zone[i]};
            queue_sum = queue_sum + {3'd0, in_zone[i] && stopped[i]};
        end

        if (veh_count == 4'd0)
            candidate = 2'd0;
        else if (veh_count <= 4'd2)
            candidate = 2'd1;
        else if (veh_count <= 4'd4)
            candidate = 2'd2;
        else
            candidate = 2'd3;
    end

    always @(posedge clk) begin
        if (!rst_n) begin
            in_zone         <= 8'd0;
            stopped         <= 8'd0;
            veh_count       <= 4'd0;
            queue           <= 4'd0;
            vehicle_present <= 1'b0;
        end else begin
            for (i = 0; i < 8; i = i + 1) begin
                in_zone[i] <= veh_valid[i] && (veh_distance[16*i +: 16] <= ZONE_MM);
                stopped[i] <= ($signed(veh_speed[16*i +: 16]) <= $signed(STOPPED_MMS));
            end
            veh_count       <= count_sum;
            queue           <= queue_sum;
            vehicle_present <= (count_sum != 4'd0);
        end
    end

    always @(posedge clk) begin
        if (!rst_n) begin
            candidate_q   <= 2'd0;
            held          <= {HOLD_W{1'b0}};
            traffic_level <= 2'd0;
        end else begin
            candidate_q <= candidate;
            if (candidate != candidate_q || candidate == traffic_level) begin
                held <= {HOLD_W{1'b0}};
            end else if (tick_ms) begin
                if (held == HOLD_MS - 1) begin
                    traffic_level <= candidate;
                    held          <= {HOLD_W{1'b0}};
                end else begin
                    held <= held + 1'b1;
                end
            end
        end
    end

endmodule

`default_nettype wire
