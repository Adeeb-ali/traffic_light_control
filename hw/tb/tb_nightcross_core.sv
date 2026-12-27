`timescale 1ns / 1ps

// One controller millisecond is 100 clocks, so one radar frame arrives about every 140 ms.
module tb_nightcross_core;

    localparam int  CLK_HZ = 10_240_000;
    localparam real CLK_NS = 1.0e9 / CLK_HZ;
    localparam int  CPM    = 100;
    localparam real BIT_NS = 1.0e9 / 256_000;

    localparam logic [5:0] L_GREEN = 6'b001_001, L_RED = 6'b100_001, L_WALK = 6'b100_100;

    logic         clk = 0, rst_n = 0, radar_rxd = 1;
    logic [15:0]  focal_px = 457;
    logic         mirror = 0, night = 0, fault_reset = 0;
    logic [63:0]  waiting_rect  = {16'sd2500, 16'sd1500, 16'sd1000, -16'sd1000};
    logic [63:0]  crossing_rect = {16'sd1499, 16'sd300, 16'sd1000, -16'sd1000};
    logic         camera_frame = 0, arm_heartbeat = 0;
    logic [7:0]   box_valid = 0;
    logic [87:0]  box_left = 0, box_right = 0;
    logic [63:0]  box_conf = 0;
    logic         camera_request = 0, camera_on_crossing = 0;
    logic [7:0]   veh_valid = 0;
    logic [127:0] veh_distance = 0, veh_speed = 0;
    logic [5:0]   lamps, person_source;
    logic [2:0]   phase, mode, track_valid;
    logic         ped_pending, fusion_done;
    logic [3:0]   fault_code, veh_count, queue;
    logic [15:0]  fault_count, radar_errors;
    logic [1:0]   traffic_level;
    logic [47:0]  track_x, track_y, track_speed, person_distance, person_speed;
    logic [8:0]   person_box;
    logic [23:0]  person_conf;
    logic [7:0]   camera_only;
    logic [31:0]  radar_frames;

    int   errors = 0, checks = 0, walks = 0;
    logic radar_on = 1, camera_on = 1, arm_on = 1;
    logic person_on = 0, ghost_on = 0;
    int   px = 0, py = 3000, pv = 0, jitter = 0;

    always #(CLK_NS / 2) clk = ~clk;

    nightcross_core #(
        .CLK_HZ(CLK_HZ), .CLKS_PER_MS(CPM)
    ) dut (.*);

    task automatic check(input logic ok, input string msg);
        checks++;
        if (!ok) begin
            errors++;
            $display("ERROR: %s (lamps %06b mode %0d fault %04b)", msg, lamps, mode, fault_code);
        end
    endtask

    task automatic ms(input int n);
        repeat (n * CPM) @(negedge clk);
    endtask

    function automatic logic [15:0] raw(input int v);
        return (v >= 0) ? (16'h8000 | v[14:0]) : {1'b0, 15'(-v)};
    endfunction

    task automatic send_byte(input logic [7:0] b);
        radar_rxd = 0;
        #BIT_NS;
        for (int i = 0; i < 8; i++) begin
            radar_rxd = b[i];
            #BIT_NS;
        end
        radar_rxd = 1;
        #BIT_NS;
    endtask

    initial forever begin
        automatic logic [239:0] f = '0;
        f[31:0]    = 32'h0003FFAA;
        f[239:224] = 16'hCC55;
        jitter = jitter ^ 1;
        if (person_on) f[95:32]  = {16'd360, raw(pv), raw(py), raw(px + jitter)};
        if (ghost_on)  f[159:96] = {16'd360, raw(0), raw(3090), raw(-416)};
        if (radar_on) for (int i = 0; i < 30; i++) send_byte(f[8*i +: 8]);
        ms(20);
    end

    initial forever begin
        ms(33);
        camera_frame  = camera_on;
        arm_heartbeat = arm_on;
        @(negedge clk);
        camera_frame  = 0;
        arm_heartbeat = 0;
    end

    always @(posedge clk) begin
        if ((|lamps[4:3]) && (|lamps[2:1])) begin
            errors++;
            $display("ERROR: conflicting lamps %06b", lamps);
        end
    end

    logic [5:0] lamps_q = L_RED;
    always @(posedge clk) begin
        lamps_q <= lamps;
        if (lamps == L_WALK && lamps_q != L_WALK) walks++;
    end

    task automatic wait_lamps(input logic [5:0] l, input int limit, input string msg);
        int n = 0;
        while (lamps !== l && n < limit) begin
            ms(10);
            n += 10;
        end
        check(lamps === l, msg);
    endtask

    task automatic set_box(input logic on, input int left, right, conf);
        box_valid[0]    = on;
        box_left[10:0]  = left;
        box_right[10:0] = right;
        box_conf[7:0]   = conf;
    endtask

    task automatic walk_in(input int from_mm, to_mm);
        person_on = 1;
        pv = -80;
        for (py = from_mm; py > to_mm; py -= 50) ms(140);
        pv = 0;
    endtask

    initial begin
        int w;
        repeat (5) @(negedge clk);
        rst_n = 1;
        ms(200);
        check(mode == 6, "must start in fallback");
        ms(4000);
        check(fault_code == 0, "no recovery with healthy sensors");
        wait_lamps(L_GREEN, 45000, "no green after start");

        ghost_on = 1;
        w = walks;
        ms(20000);
        check(walks == w && !ped_pending && track_valid == 0, "ghost target triggered a request");

        walk_in(4000, 2200);
        ms(1000);
        check(track_valid != 0, "person not tracked");
        check(!ped_pending, "radar alone must not confirm by day");
        set_box(1, 280, 360, 77);
        ms(200);
        check(person_source != 0, "weak camera box plus radar must confirm");
        wait_lamps(L_WALK, 45000, "no walk for a waiting person");

        py = 1000;
        pv = -80;
        ms(9000);
        check(lamps == L_WALK, "walk not extended while a person is on the crossing");
        person_on = 0;
        set_box(0, 0, 0, 0);
        wait_lamps(L_GREEN, 20000, "no return to green");

        night = 1;
        walk_in(4000, 2200);
        ms(300);
        check(ped_pending || phase != 0, "radar-only person not accepted at night");
        wait_lamps(L_WALK, 45000, "no walk at night");
        person_on = 0;
        night = 0;
        wait_lamps(L_GREEN, 40000, "no green after the night walk");

        for (int i = 0; i < 6; i++) begin
            veh_valid[i] = 1;
            veh_distance[16*i +: 16] = 500 * (i + 1);
        end
        ms(2500);
        check(traffic_level == 3 && mode == 3, "heavy traffic mode not selected");
        veh_valid = 0;
        ms(2500);
        check(mode == 5, "no-demand mode not selected");

        for (int s = 0; s < 3; s++) begin
            case (s)
                0: radar_on = 0;
                1: camera_on = 0;
                2: arm_on = 0;
            endcase
            ms(1300);
            check(fault_code == (1 << s) && mode == 6, $sformatf("lost source %0d not handled", s));
            radar_on = 1;
            camera_on = 1;
            arm_on = 1;
            ms(3500);
            check(fault_code == 0, $sformatf("source %0d did not recover", s));
        end
        check(radar_errors == 0, "radar errors on a clean line");

        if (errors == 0) $display("PASS tb_nightcross_core: %0d checks, %0d walks, %0d radar frames",
                                  checks, walks, radar_frames);
        else             $display("FAIL tb_nightcross_core: %0d errors", errors);
        $finish;
    end

endmodule
