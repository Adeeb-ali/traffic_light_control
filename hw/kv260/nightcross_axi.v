`timescale 1ns / 1ps
`default_nettype none

// AXI4-Lite register interface. The register map is in hw/kv260/REGISTERS.md.
module nightcross_axi #(
    parameter integer CLK_HZ      = 100_000_000,
    parameter integer CLKS_PER_MS = 100_000
) (
    (* X_INTERFACE_INFO = "xilinx.com:signal:clock:1.0 s_axi_aclk CLK" *)
    (* X_INTERFACE_PARAMETER = "ASSOCIATED_BUSIF s_axi, ASSOCIATED_RESET s_axi_aresetn" *)
    input  wire        s_axi_aclk,
    input  wire        s_axi_aresetn,
    input  wire [7:0]  s_axi_awaddr,
    input  wire [2:0]  s_axi_awprot,
    input  wire        s_axi_awvalid,
    output wire        s_axi_awready,
    input  wire [31:0] s_axi_wdata,
    input  wire [3:0]  s_axi_wstrb,
    input  wire        s_axi_wvalid,
    output wire        s_axi_wready,
    output wire [1:0]  s_axi_bresp,
    output reg         s_axi_bvalid,
    input  wire        s_axi_bready,
    input  wire [7:0]  s_axi_araddr,
    input  wire [2:0]  s_axi_arprot,
    input  wire        s_axi_arvalid,
    output wire        s_axi_arready,
    output reg  [31:0] s_axi_rdata,
    output wire [1:0]  s_axi_rresp,
    output reg         s_axi_rvalid,
    input  wire        s_axi_rready,
    input  wire        radar_rxd,
    output wire        fan_en_b
);

    localparam [31:0] DESIGN_ID = 32'h4E43_0001;
    localparam integer FIFO_AW  = 9;

    wire clk   = s_axi_aclk;
    wire rst_n = s_axi_aresetn;

    assign fan_en_b    = 1'b0;
    assign s_axi_bresp = 2'b00;
    assign s_axi_rresp = 2'b00;

    wire       write = s_axi_awvalid && s_axi_wvalid && !s_axi_bvalid;
    wire       read  = s_axi_arvalid && !s_axi_rvalid;
    wire [5:0] waddr = s_axi_awaddr[7:2];
    wire [5:0] raddr = s_axi_araddr[7:2];

    assign s_axi_awready = write;
    assign s_axi_wready  = write;
    assign s_axi_arready = read;

    reg         camera_frame;
    reg         arm_heartbeat;
    reg         fault_reset;
    reg [18:0]  cfg;
    reg [63:0]  waiting_rect;
    reg [63:0]  crossing_rect;

    reg [1:0]   flags_shadow;
    reg [15:0]  valid_shadow;
    reg [31:0]  box_shadow [0:7];
    reg [31:0]  veh_shadow [0:7];

    reg [1:0]   camera_flags;
    reg [7:0]   box_valid;
    reg [87:0]  box_left;
    reg [87:0]  box_right;
    reg [63:0]  box_conf;
    reg [7:0]   veh_valid;
    reg [127:0] veh_distance;
    reg [127:0] veh_speed;

    wire commit  = write && (waddr == 6'h01) && s_axi_wdata[0];
    integer i;

    always @(posedge clk) begin
        if (!rst_n) begin
            s_axi_bvalid  <= 1'b0;
            camera_frame  <= 1'b0;
            arm_heartbeat <= 1'b0;
            fault_reset   <= 1'b0;
            cfg           <= 19'd600;
            waiting_rect  <= 64'd0;
            crossing_rect <= 64'd0;
            flags_shadow  <= 2'd0;
            valid_shadow  <= 16'd0;
            camera_flags  <= 2'd0;
            box_valid     <= 8'd0;
            box_left      <= 88'd0;
            box_right     <= 88'd0;
            box_conf      <= 64'd0;
            veh_valid     <= 8'd0;
            veh_distance  <= 128'd0;
            veh_speed     <= 128'd0;
            for (i = 0; i < 8; i = i + 1) begin
                box_shadow[i] <= 32'd0;
                veh_shadow[i] <= 32'd0;
            end
        end else begin
            camera_frame  <= commit;
            arm_heartbeat <= write && (waddr == 6'h01) && s_axi_wdata[1];
            fault_reset   <= write && (waddr == 6'h01) && s_axi_wdata[2];

            if (write)
                s_axi_bvalid <= 1'b1;
            else if (s_axi_bready)
                s_axi_bvalid <= 1'b0;

            if (write) begin
                case (waddr)
                    6'h02: cfg                  <= s_axi_wdata[18:0];
                    6'h03: waiting_rect[31:0]   <= s_axi_wdata;
                    6'h04: waiting_rect[63:32]  <= s_axi_wdata;
                    6'h05: crossing_rect[31:0]  <= s_axi_wdata;
                    6'h06: crossing_rect[63:32] <= s_axi_wdata;
                    6'h07: flags_shadow         <= s_axi_wdata[1:0];
                    6'h08: valid_shadow         <= s_axi_wdata[15:0];
                    default: ;
                endcase
                if (waddr[5:3] == 3'b010)
                    box_shadow[waddr[2:0]] <= s_axi_wdata;
                if (waddr[5:3] == 3'b011)
                    veh_shadow[waddr[2:0]] <= s_axi_wdata;
            end

            // One write applies the whole camera frame at once.
            if (commit) begin
                camera_flags <= flags_shadow;
                box_valid    <= valid_shadow[7:0];
                veh_valid    <= valid_shadow[15:8];
                for (i = 0; i < 8; i = i + 1) begin
                    box_left[11*i +: 11]     <= box_shadow[i][10:0];
                    box_right[11*i +: 11]    <= box_shadow[i][21:11];
                    box_conf[8*i +: 8]       <= box_shadow[i][31:24];
                    veh_distance[16*i +: 16] <= veh_shadow[i][15:0];
                    veh_speed[16*i +: 16]    <= veh_shadow[i][31:16];
                end
            end
        end
    end

    // Radar bytes received by the ARM over USB are replayed on an internal UART line.
    reg  [7:0]         fifo [0:(1 << FIFO_AW)-1];
    reg  [FIFO_AW:0]   wr_ptr;
    reg  [FIFO_AW:0]   rd_ptr;
    wire [FIFO_AW:0]   level      = wr_ptr - rd_ptr;
    wire               fifo_full  = level[FIFO_AW];
    wire               fifo_push  = write && (waddr == 6'h20) && !fifo_full;
    wire               relay_busy;
    wire               relay_line;
    reg                relay_start;
    reg  [7:0]         relay_data;

    always @(posedge clk) begin
        if (fifo_push)
            fifo[wr_ptr[FIFO_AW-1:0]] <= s_axi_wdata[7:0];
        relay_data <= fifo[rd_ptr[FIFO_AW-1:0]];
    end

    reg [1:0] relay_wait;

    always @(posedge clk) begin
        if (!rst_n) begin
            wr_ptr      <= {(FIFO_AW+1){1'b0}};
            rd_ptr      <= {(FIFO_AW+1){1'b0}};
            relay_start <= 1'b0;
            relay_wait  <= 2'd0;
        end else begin
            relay_start <= 1'b0;
            if (fifo_push)
                wr_ptr <= wr_ptr + 1'b1;
            if (relay_start) begin
                rd_ptr     <= rd_ptr + 1'b1;
                relay_wait <= 2'd0;
            end else if (relay_busy || level == 0) begin
                relay_wait <= 2'd0;
            end else if (relay_wait != 2'd3) begin
                relay_wait <= relay_wait + 2'd1;
            end else begin
                relay_start <= 1'b1;
            end
        end
    end

    uart_tx #(.CLK_HZ (CLK_HZ)) u_radar_relay (
        .clk      (clk),
        .rst_n    (rst_n),
        .data     (relay_data),
        .stop_bit (1'b1),
        .start    (relay_start),
        .txd      (relay_line),
        .busy     (relay_busy)
    );

    wire [5:0]  lamps;
    wire [2:0]  phase;
    wire [2:0]  mode;
    wire        ped_pending;
    wire [3:0]  fault_code;
    wire [15:0] fault_count;
    wire [1:0]  traffic_level;
    wire [3:0]  veh_count;
    wire [3:0]  queue;
    wire [2:0]  track_valid;
    wire [47:0] track_x;
    wire [47:0] track_y;
    wire [47:0] track_speed;
    wire [5:0]  person_source;
    wire [8:0]  person_box;
    wire [47:0] person_distance;
    wire [23:0] person_conf;
    wire [7:0]  camera_only;
    wire        fusion_done;
    wire [31:0] radar_frames;
    wire [15:0] radar_errors;
    reg  [31:0] fusion_count;

    always @(posedge clk) begin
        if (!rst_n)
            fusion_count <= 32'd0;
        else if (fusion_done)
            fusion_count <= fusion_count + 32'd1;
    end

    nightcross_core #(
        .CLK_HZ      (CLK_HZ),
        .CLKS_PER_MS (CLKS_PER_MS)
    ) u_core (
        .clk                (clk),
        .rst_n              (rst_n),
        .radar_rxd          (cfg[18] ? relay_line : radar_rxd),
        .focal_px           (cfg[15:0]),
        .mirror             (cfg[16]),
        .night              (cfg[17]),
        .waiting_rect       (waiting_rect),
        .crossing_rect      (crossing_rect),
        .fault_reset        (fault_reset),
        .camera_frame       (camera_frame),
        .arm_heartbeat      (arm_heartbeat),
        .box_valid          (box_valid),
        .box_left           (box_left),
        .box_right          (box_right),
        .box_conf           (box_conf),
        .camera_request     (camera_flags[0]),
        .camera_on_crossing (camera_flags[1]),
        .veh_valid          (veh_valid),
        .veh_distance       (veh_distance),
        .veh_speed          (veh_speed),
        .lamps              (lamps),
        .phase              (phase),
        .mode               (mode),
        .ped_pending        (ped_pending),
        .fault_code         (fault_code),
        .fault_count        (fault_count),
        .traffic_level      (traffic_level),
        .veh_count          (veh_count),
        .queue              (queue),
        .track_valid        (track_valid),
        .track_x            (track_x),
        .track_y            (track_y),
        .track_speed        (track_speed),
        .person_source      (person_source),
        .person_box         (person_box),
        .person_distance    (person_distance),
        .person_speed       (),
        .person_conf        (person_conf),
        .camera_only        (camera_only),
        .fusion_done        (fusion_done),
        .radar_frames       (radar_frames),
        .radar_errors       (radar_errors)
    );

    always @(posedge clk) begin
        if (!rst_n) begin
            s_axi_rvalid <= 1'b0;
            s_axi_rdata  <= 32'd0;
        end else if (read) begin
            s_axi_rvalid <= 1'b1;
            case (raddr)
                6'h00: s_axi_rdata <= DESIGN_ID;
                6'h02: s_axi_rdata <= {13'd0, cfg};
                6'h03: s_axi_rdata <= waiting_rect[31:0];
                6'h04: s_axi_rdata <= waiting_rect[63:32];
                6'h05: s_axi_rdata <= crossing_rect[31:0];
                6'h06: s_axi_rdata <= crossing_rect[63:32];
                6'h20: s_axi_rdata <= {{(31-FIFO_AW){1'b0}}, level};
                6'h21: s_axi_rdata <= {2'd0, track_valid, queue, veh_count, traffic_level,
                                       fault_code, ped_pending, mode, phase, lamps};
                6'h22: s_axi_rdata <= {radar_errors, fault_count};
                6'h23: s_axi_rdata <= radar_frames;
                6'h24: s_axi_rdata <= {9'd0, camera_only, person_box, person_source};
                6'h25: s_axi_rdata <= {8'd0, person_conf};
                6'h26: s_axi_rdata <= {track_y[15:0],  track_x[15:0]};
                6'h27: s_axi_rdata <= {track_y[31:16], track_x[31:16]};
                6'h28: s_axi_rdata <= {track_y[47:32], track_x[47:32]};
                6'h29: s_axi_rdata <= {person_distance[15:0],  track_speed[15:0]};
                6'h2A: s_axi_rdata <= {person_distance[31:16], track_speed[31:16]};
                6'h2B: s_axi_rdata <= {person_distance[47:32], track_speed[47:32]};
                6'h2C: s_axi_rdata <= fusion_count;
                default: s_axi_rdata <= 32'd0;
            endcase
        end else if (s_axi_rready) begin
            s_axi_rvalid <= 1'b0;
        end
    end

endmodule

`default_nettype wire
