`timescale 1ns / 1ps
`default_nettype none

module nightcross_core #(
    parameter integer CLK_HZ            = 100_000_000,
    parameter integer CLKS_PER_MS       = CLK_HZ / 1000,
    parameter integer RADAR_TIMEOUT_MS  = 500,
    parameter integer CAMERA_TIMEOUT_MS = 500,
    parameter integer ARM_TIMEOUT_MS    = 1000
) (
    input  wire         clk,
    input  wire         rst_n,
    input  wire         radar_rxd,

    input  wire [15:0]  focal_px,
    input  wire         mirror,
    input  wire         night,
    input  wire [63:0]  waiting_rect,
    input  wire [63:0]  crossing_rect,
    input  wire         fault_reset,

    input  wire         camera_frame,
    input  wire         arm_heartbeat,
    input  wire [7:0]   box_valid,
    input  wire [87:0]  box_left,
    input  wire [87:0]  box_right,
    input  wire [63:0]  box_conf,
    input  wire         camera_request,
    input  wire         camera_on_crossing,
    input  wire [7:0]   veh_valid,
    input  wire [127:0] veh_distance,
    input  wire [127:0] veh_speed,

    output wire [5:0]   lamps,
    output wire [2:0]   phase,
    output wire [2:0]   mode,
    output wire         ped_pending,
    output wire [3:0]   fault_code,
    output wire [15:0]  fault_count,
    output wire [1:0]   traffic_level,
    output wire [3:0]   veh_count,
    output wire [3:0]   queue,
    output wire [2:0]   track_valid,
    output wire [47:0]  track_x,
    output wire [47:0]  track_y,
    output wire [47:0]  track_speed,
    output wire [5:0]   person_source,
    output wire [8:0]   person_box,
    output wire [47:0]  person_distance,
    output wire [47:0]  person_speed,
    output wire [23:0]  person_conf,
    output wire [7:0]   camera_only,
    output wire         fusion_done,
    output wire [31:0]  radar_frames,
    output wire [15:0]  radar_errors
);

    localparam integer DIV_W    = $clog2(CLKS_PER_MS);
    localparam [2:0]   PH_GREEN = 3'd0;

    reg [DIV_W-1:0] div;
    reg             tick_ms;

    always @(posedge clk) begin
        if (!rst_n) begin
            div     <= {DIV_W{1'b0}};
            tick_ms <= 1'b0;
        end else begin
            tick_ms <= (div == CLKS_PER_MS - 1);
            div     <= (div == CLKS_PER_MS - 1) ? {DIV_W{1'b0}} : div + 1'b1;
        end
    end

    wire [2:0]  raw_valid;
    wire [47:0] raw_x;
    wire [47:0] raw_y;
    wire [47:0] raw_speed;
    wire        radar_frame;

    radar_frontend #(.CLK_HZ (CLK_HZ)) u_radar_frontend (
        .clk          (clk),
        .rst_n        (rst_n),
        .radar_rxd    (radar_rxd),
        .target_valid (raw_valid),
        .target_x     (raw_x),
        .target_y     (raw_y),
        .target_speed (raw_speed),
        .target_res   (),
        .frame_valid  (radar_frame),
        .frame_count  (radar_frames),
        .error_count  (radar_errors)
    );

    wire [2:0] track_coasting;
    wire       track_update;

    radar_target_filter u_target_filter (
        .clk            (clk),
        .rst_n          (rst_n),
        .frame_valid    (radar_frame),
        .target_valid   (raw_valid),
        .target_x       (raw_x),
        .target_y       (raw_y),
        .target_speed   (raw_speed),
        .track_valid    (track_valid),
        .track_coasting (track_coasting),
        .track_x        (track_x),
        .track_y        (track_y),
        .track_speed    (track_speed),
        .update         (track_update)
    );

    // Fusion works on a snapshot, so new radar or camera data cannot change it mid-run.
    reg         fuse_pending;
    reg         fuse_busy;
    reg         fuse_start;
    reg [2:0]   snap_valid;
    reg [2:0]   snap_coasting;
    reg [47:0]  snap_x;
    reg [47:0]  snap_y;
    reg [47:0]  snap_speed;
    reg [7:0]   snap_box_valid;
    reg [87:0]  snap_box_left;
    reg [87:0]  snap_box_right;
    reg [63:0]  snap_box_conf;

    always @(posedge clk) begin
        if (!rst_n) begin
            fuse_pending <= 1'b0;
            fuse_busy    <= 1'b0;
            fuse_start   <= 1'b0;
        end else begin
            fuse_start <= 1'b0;
            if (fusion_done)
                fuse_busy <= 1'b0;
            if (fuse_pending && !fuse_busy) begin
                fuse_pending <= track_update || camera_frame;
                fuse_busy    <= 1'b1;
                fuse_start   <= 1'b1;
            end else if (track_update || camera_frame) begin
                fuse_pending <= 1'b1;
            end
        end
    end

    always @(posedge clk) begin
        if (fuse_pending && !fuse_busy) begin
            snap_valid     <= track_valid;
            snap_coasting  <= track_coasting;
            snap_x         <= track_x;
            snap_y         <= track_y;
            snap_speed     <= track_speed;
            snap_box_valid <= box_valid;
            snap_box_left  <= box_left;
            snap_box_right <= box_right;
            snap_box_conf  <= box_conf;
        end
    end

    wire [2:0] zone_waiting;
    wire [2:0] zone_crossing;
    wire [2:0] zone_approaching;

    pedestrian_zone_detector u_zone_detector (
        .clk           (clk),
        .rst_n         (rst_n),
        .start         (fuse_start),
        .waiting_rect  (waiting_rect),
        .crossing_rect (crossing_rect),
        .track_valid   (snap_valid),
        .track_x       (snap_x),
        .track_y       (snap_y),
        .track_speed   (snap_speed),
        .waiting       (zone_waiting),
        .crossing      (zone_crossing),
        .approaching   (zone_approaching),
        .done          ()
    );

    sensor_fusion u_sensor_fusion (
        .clk             (clk),
        .rst_n           (rst_n),
        .start           (fuse_start),
        .focal_px        (focal_px),
        .mirror          (mirror),
        .night           (night),
        .track_valid     (snap_valid),
        .track_coasting  (snap_coasting),
        .track_x         (snap_x),
        .track_y         (snap_y),
        .track_speed     (snap_speed),
        .box_valid       (snap_box_valid),
        .box_left        (snap_box_left),
        .box_right       (snap_box_right),
        .box_conf        (snap_box_conf),
        .person_source   (person_source),
        .person_box      (person_box),
        .person_distance (person_distance),
        .person_speed    (person_speed),
        .person_conf     (person_conf),
        .camera_only     (camera_only),
        .done            (fusion_done)
    );

    wire [2:0] confirmed = {|person_source[5:4], |person_source[3:2], |person_source[1:0]};
    reg        radar_request;
    reg        radar_on_crossing;

    // A walk is extended for any tracked target on the crossing, confirmed or not.
    always @(posedge clk) begin
        if (!rst_n) begin
            radar_request     <= 1'b0;
            radar_on_crossing <= 1'b0;
        end else if (fusion_done) begin
            radar_request     <= |(confirmed & (zone_waiting | zone_approaching));
            radar_on_crossing <= |zone_crossing;
        end
    end

    wire        vehicle_present;
    wire        gap_safe;
    wire [15:0] green_target_ms;
    wire        sensor_fault;
    wire        interlock_fault;

    vehicle_density_estimator u_density (
        .clk             (clk),
        .rst_n           (rst_n),
        .tick_ms         (tick_ms),
        .veh_valid       (veh_valid),
        .veh_distance    (veh_distance),
        .veh_speed       (veh_speed),
        .veh_count       (veh_count),
        .queue           (queue),
        .vehicle_present (vehicle_present),
        .traffic_level   (traffic_level)
    );

    adaptive_timer u_adaptive_timer (
        .clk             (clk),
        .rst_n           (rst_n),
        .green_active    (phase == PH_GREEN),
        .queue           (queue),
        .camera_ok       (!fault_code[1]),
        .veh_valid       (veh_valid),
        .veh_distance    (veh_distance),
        .veh_speed       (veh_speed),
        .green_target_ms (green_target_ms),
        .gap_safe        (gap_safe)
    );

    system_monitor #(
        .RADAR_TIMEOUT_MS  (RADAR_TIMEOUT_MS),
        .CAMERA_TIMEOUT_MS (CAMERA_TIMEOUT_MS),
        .ARM_TIMEOUT_MS    (ARM_TIMEOUT_MS)
    ) u_system_monitor (
        .clk             (clk),
        .rst_n           (rst_n),
        .tick_ms         (tick_ms),
        .radar_frame     (radar_frame),
        .camera_frame    (camera_frame),
        .arm_heartbeat   (arm_heartbeat),
        .interlock_fault (interlock_fault),
        .fault_code      (fault_code),
        .sensor_fault    (sensor_fault),
        .fault_count     (fault_count)
    );

    traffic_controller u_traffic_controller (
        .clk             (clk),
        .rst_n           (rst_n),
        .tick_ms         (tick_ms),
        .ped_request     (radar_request || camera_request),
        .ped_on_crossing (radar_on_crossing || camera_on_crossing),
        .vehicle_present (vehicle_present),
        .traffic_level   (traffic_level),
        .gap_safe        (gap_safe),
        .green_target_ms (green_target_ms),
        .night           (night),
        .sensor_fault    (sensor_fault),
        .fault_reset     (fault_reset),
        .lamps           (lamps),
        .phase           (phase),
        .mode            (mode),
        .ped_pending     (ped_pending),
        .interlock_fault (interlock_fault)
    );

endmodule

`default_nettype wire
