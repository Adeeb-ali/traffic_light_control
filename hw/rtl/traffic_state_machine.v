`timescale 1ns / 1ps
`default_nettype none

module traffic_state_machine #(
    parameter integer MIN_GREEN_MS = 10_000,
    parameter integer MAX_GREEN_MS = 30_000,
    parameter integer YELLOW_MS    = 3_000,
    parameter integer ALL_RED_MS   = 1_000,
    parameter integer MIN_WALK_MS  = 7_000,
    parameter integer MAX_WALK_MS  = 20_000,
    parameter integer CLEAR_MS     = 4_000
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
    input  wire        interlock_fault,
    output reg  [5:0]  lamps,
    output reg  [2:0]  phase,
    output reg  [2:0]  mode,
    output reg         ped_pending
);

    localparam [2:0] PH_GREEN       = 3'd0;
    localparam [2:0] PH_YELLOW      = 3'd1;
    localparam [2:0] PH_RED_TO_WALK = 3'd2;
    localparam [2:0] PH_WALK        = 3'd3;
    localparam [2:0] PH_CLEAR       = 3'd4;
    localparam [2:0] PH_RED_TO_VEH  = 3'd5;
    localparam [2:0] PH_FAULT       = 3'd6;

    localparam [2:0] MODE_PED_PRIORITY = 3'd1;
    localparam [2:0] MODE_NORMAL       = 3'd2;
    localparam [2:0] MODE_HEAVY        = 3'd3;
    localparam [2:0] MODE_NIGHT        = 3'd4;
    localparam [2:0] MODE_NO_DEMAND    = 3'd5;
    localparam [2:0] MODE_FALLBACK     = 3'd6;

    localparam [1:0] LEVEL_EMPTY = 2'd0;
    localparam [1:0] LEVEL_HEAVY = 2'd3;

    // {veh_red, veh_yellow, veh_green, ped_walk, ped_clear, ped_stop}
    localparam [5:0] LAMPS_GREEN   = 6'b001_001;
    localparam [5:0] LAMPS_YELLOW  = 6'b010_001;
    localparam [5:0] LAMPS_ALL_RED = 6'b100_001;
    localparam [5:0] LAMPS_WALK    = 6'b100_100;
    localparam [5:0] LAMPS_CLEAR   = 6'b100_010;

    reg  [15:0] elapsed;
    reg  [15:0] green_limit;
    reg         phase_done;
    reg  [2:0]  phase_next;
    wire [15:0] held = (&elapsed) ? elapsed : elapsed + 16'd1;

    wire heavy      = (traffic_level == LEVEL_HEAVY);
    wire early_walk = !heavy && gap_safe;

    always @(*) begin
        if (green_target_ms < MIN_GREEN_MS)
            green_limit = MIN_GREEN_MS;
        else if (green_target_ms > MAX_GREEN_MS)
            green_limit = MAX_GREEN_MS;
        else
            green_limit = green_target_ms;
    end

    always @(*) begin
        phase_done = 1'b0;
        phase_next = phase;
        case (phase)
            PH_GREEN: begin
                phase_next = PH_YELLOW;
                if (sensor_fault)
                    phase_done = (held >= MAX_GREEN_MS);
                else
                    phase_done = ped_pending && (held >= MIN_GREEN_MS) &&
                                 (early_walk || held >= green_limit);
            end
            PH_YELLOW: begin
                phase_next = PH_RED_TO_WALK;
                phase_done = (held >= YELLOW_MS);
            end
            PH_RED_TO_WALK: begin
                phase_next = PH_WALK;
                phase_done = (held >= ALL_RED_MS);
            end
            PH_WALK: begin
                phase_next = PH_CLEAR;
                phase_done = (held >= MIN_WALK_MS) &&
                             (sensor_fault || !ped_on_crossing || held >= MAX_WALK_MS);
            end
            PH_CLEAR: begin
                phase_next = PH_RED_TO_VEH;
                phase_done = (held >= CLEAR_MS);
            end
            PH_RED_TO_VEH: begin
                phase_next = PH_GREEN;
                phase_done = (held >= ALL_RED_MS);
            end
            default: begin
                phase_next = PH_RED_TO_VEH;
                phase_done = 1'b0;
            end
        endcase
    end

    always @(posedge clk) begin
        if (!rst_n) begin
            phase   <= PH_RED_TO_VEH;
            elapsed <= 16'd0;
        end else if (interlock_fault) begin
            phase   <= PH_FAULT;
            elapsed <= 16'd0;
        end else if (phase > PH_RED_TO_VEH) begin
            phase   <= PH_RED_TO_VEH;
            elapsed <= 16'd0;
        end else if (tick_ms) begin
            if (phase_done) begin
                phase   <= phase_next;
                elapsed <= 16'd0;
            end else begin
                elapsed <= held;
            end
        end
    end

    // Requests stay latched until served: radar can lose a person who stands still.
    always @(posedge clk) begin
        if (!rst_n)
            ped_pending <= 1'b0;
        else if (phase == PH_WALK)
            ped_pending <= 1'b0;
        else if (ped_request)
            ped_pending <= 1'b1;
    end

    always @(*) begin
        case (phase)
            PH_GREEN:  lamps = LAMPS_GREEN;
            PH_YELLOW: lamps = LAMPS_YELLOW;
            PH_WALK:   lamps = LAMPS_WALK;
            PH_CLEAR:  lamps = LAMPS_CLEAR;
            default:   lamps = LAMPS_ALL_RED;
        endcase
    end

    always @(posedge clk) begin
        if (!rst_n)
            mode <= MODE_NO_DEMAND;
        else if (sensor_fault || interlock_fault)
            mode <= MODE_FALLBACK;
        else if (!ped_pending && !vehicle_present && traffic_level == LEVEL_EMPTY)
            mode <= MODE_NO_DEMAND;
        else if (night)
            mode <= MODE_NIGHT;
        else if (heavy)
            mode <= MODE_HEAVY;
        else if (ped_pending && traffic_level == LEVEL_EMPTY)
            mode <= MODE_PED_PRIORITY;
        else
            mode <= MODE_NORMAL;
    end

endmodule

`default_nettype wire
