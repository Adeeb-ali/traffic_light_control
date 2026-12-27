`timescale 1ns / 1ps

module tb_vehicle_demand;

    localparam int HOLD = 20;

    logic         clk = 0, rst_n = 0, tick_ms = 0;
    logic [7:0]   veh_valid = 0;
    logic [127:0] veh_distance = 0, veh_speed = 0;
    logic [3:0]   veh_count, queue;
    logic         vehicle_present, green_active = 0, camera_ok = 1, gap_safe;
    logic [1:0]   traffic_level;
    logic [15:0]  green_target_ms;
    int           errors = 0, checks = 0, safe_seen = 0;

    always #5 clk = ~clk;
    always @(negedge clk) tick_ms = ~tick_ms;

    vehicle_density_estimator #(.HOLD_MS(HOLD)) u_density (.*);
    adaptive_timer u_timer (.*);

    task automatic check(input logic ok, input string msg);
        checks++;
        if (!ok) begin
            errors++;
            if (errors < 15) $display("ERROR: %s at %0t", msg, $time);
        end
    endtask

    task automatic vehicle(input int i, input logic v, input int range_mm, speed);
        veh_valid[i]            = v;
        veh_distance[16*i +: 16] = range_mm;
        veh_speed[16*i +: 16]    = speed;
    endtask

    task automatic set_queue(input int n);
        for (int i = 0; i < 8; i++) vehicle(i, i < n, 500, 0);
    endtask

    task automatic cycles(input int n);
        repeat (n) @(negedge clk);
    endtask

    function automatic int level_of(input int n);
        return (n == 0) ? 0 : (n <= 2) ? 1 : (n <= 4) ? 2 : 3;
    endfunction

    task automatic compare_model;
        automatic int   n = 0, q = 0, d, s;
        automatic logic safe = camera_ok;
        for (int i = 0; i < 8; i++) begin
            d = veh_distance[16*i +: 16];
            s = $signed(veh_speed[16*i +: 16]);
            if (veh_valid[i]) begin
                if (d <= 3000) begin
                    n++;
                    if (s <= 100) q++;
                end
                if (s > 0 && d <= 4 * s) safe = 0;
            end
        end
        check(veh_count == n && queue == q && vehicle_present == (n > 0), "vehicle count");
        check(gap_safe == safe, "gap test");
        if (safe) safe_seen++;
        q = 10_000 + 2_000 * q;
        if (q > 30_000) q = 30_000;
        if (!green_active) check(green_target_ms == q, "green target");
    endtask

    initial begin
        cycles(4);
        rst_n = 1;

        vehicle(0, 1, 2500, 500);
        cycles(5);
        check(gap_safe, "problem 8: car A alone is safe");
        vehicle(1, 1, 1000, 500);
        cycles(5);
        check(!gap_safe, "problem 8: car B is not safe");

        for (int n = 0; n <= 8; n++) begin
            set_queue(n);
            cycles(2 * HOLD + 10);
            check(traffic_level == level_of(n), $sformatf("problem 10: level for %0d cars", n));
            check(green_target_ms == 10_000 + 2_000 * n, $sformatf("problem 9: green for %0d cars", n));
        end

        green_active = 1;
        set_queue(1);
        cycles(2 * HOLD + 10);
        check(green_target_ms == 26_000, "green target changed during green");
        green_active = 0;

        set_queue(0);
        cycles(2 * HOLD + 10);
        repeat (20) begin
            set_queue(6);
            cycles(2 * HOLD - 10);
            set_queue(0);
            cycles(10);
        end
        check(traffic_level == 0, "level flickered on short bursts");
        set_queue(6);
        cycles(2 * HOLD - 4);
        check(traffic_level == 0, "level changed before the hold time");
        cycles(10);
        check(traffic_level == 3, "level did not change after the hold time");

        repeat (20000) begin
            for (int i = 0; i < 8; i++) begin
                automatic int s = $urandom_range(0, 1500) - 300;
                automatic int d = ($urandom_range(0, 3) == 0 && s > 0) ? 4 * s + $urandom_range(0, 2) - 1
                                                                       : $urandom_range(0, 9000);
                if ($urandom_range(0, 9) == 0) d = 2999 + $urandom_range(0, 2);
                if ($urandom_range(0, 9) == 0) s = 99 + $urandom_range(0, 2);
                if ($urandom_range(0, 99) == 0) begin
                    s = $urandom_range(0, 65535) - 32768;
                    d = $urandom_range(0, 65535);
                end
                vehicle(i, $urandom_range(0, 3) == 0, d, s);
            end
            camera_ok    = ($urandom_range(0, 9) != 0);
            green_active = $urandom_range(0, 1);
            cycles(5);
            compare_model();
        end

        check(safe_seen > 1000, "too few safe gaps in the random test");
        if (errors == 0) $display("PASS tb_vehicle_demand: %0d checks", checks);
        else             $display("FAIL tb_vehicle_demand: %0d errors", errors);
        $finish;
    end

endmodule
