`timescale 1ns / 1ps

module tb_traffic_controller #(
    parameter int SCALE  = 100,
    parameter int CYCLES = 10_000
);

    localparam int MIN_GREEN = 10_000 / SCALE;
    localparam int MAX_GREEN = 30_000 / SCALE;
    localparam int YELLOW    = 3_000 / SCALE;
    localparam int ALL_RED   = 1_000 / SCALE;
    localparam int MIN_WALK  = 7_000 / SCALE;
    localparam int MAX_WALK  = 20_000 / SCALE;
    localparam int CLEAR     = 4_000 / SCALE;
    localparam int MAX_WAIT  = CLEAR + ALL_RED + MAX_GREEN + YELLOW + ALL_RED;

    localparam logic [5:0] L_GREEN = 6'b001_001, L_YELLOW = 6'b010_001, L_RED = 6'b100_001,
                           L_WALK = 6'b100_100, L_CLEAR = 6'b100_010;

    logic        clk = 0;
    logic        rst_n = 0;
    logic        tick_ms = 0;
    logic        ped_request = 0;
    logic        ped_on_crossing = 0;
    logic        vehicle_present = 0;
    logic [1:0]  traffic_level = 0;
    logic        gap_safe = 0;
    logic [15:0] green_target_ms = MIN_GREEN;
    logic        night = 0;
    logic        sensor_fault = 0;
    logic        fault_reset = 0;
    logic [5:0]  lamps;
    logic [2:0]  phase, mode;
    logic        ped_pending, interlock_fault;

    int          errors = 0;
    int          walks = 0;
    int          max_wait = 0;
    int          wait_ms = -1;
    int          held = 0;
    int          last_held = 0;
    logic [5:0]  cur = L_RED;
    logic [5:0]  prev = L_CLEAR;
    logic        monitor_on = 0;

    always #5 clk = ~clk;
    always @(negedge clk) tick_ms = ~tick_ms;

    traffic_controller #(
        .MIN_GREEN_MS(MIN_GREEN), .MAX_GREEN_MS(MAX_GREEN), .YELLOW_MS(YELLOW),
        .ALL_RED_MS(ALL_RED), .MIN_WALK_MS(MIN_WALK), .MAX_WALK_MS(MAX_WALK),
        .CLEAR_MS(CLEAR), .FLASH_HALF_MS(5)
    ) dut (.*);

    task automatic fail(input string msg);
        errors++;
        if (errors < 20) $display("ERROR: %s at %0t", msg, $time);
    endtask

    function automatic int min_time(input logic [5:0] l);
        case (l)
            L_GREEN:  return MIN_GREEN;
            L_YELLOW: return YELLOW;
            L_WALK:   return MIN_WALK;
            L_CLEAR:  return CLEAR;
            default:  return ALL_RED;
        endcase
    endfunction

    function automatic logic legal_step(input logic [5:0] l_prev, l_from, l_to);
        case (l_from)
            L_GREEN:  return l_to == L_YELLOW;
            L_YELLOW: return l_to == L_RED;
            L_WALK:   return l_to == L_CLEAR;
            L_CLEAR:  return l_to == L_RED;
            L_RED:    return l_to == ((l_prev == L_YELLOW) ? L_WALK : L_GREEN);
            default:  return 0;
        endcase
    endfunction

    always @(posedge clk) begin
        if ((|lamps[4:3]) && (|lamps[2:1])) fail("green/yellow with walk/clear");
        if (monitor_on) begin
            if (interlock_fault) fail("interlock tripped on normal operation");
            if (lamps !== cur) begin
                if (!legal_step(prev, cur, lamps))
                    fail($sformatf("illegal step %06b -> %06b", cur, lamps));
                if (held < min_time(cur))
                    fail($sformatf("%06b held %0d", cur, held));
                if (cur == L_WALK && held > MAX_WALK) fail("walk too long");
                if (lamps == L_WALK) walks++;
                last_held = held;
                prev = cur;
                cur  = lamps;
                held = 0;
            end
            if (tick_ms) held++;

            if (phase == 3) begin
                if (wait_ms > max_wait) max_wait = wait_ms;
                wait_ms = -1;
            end else if (wait_ms >= 0) begin
                if (tick_ms) wait_ms++;
                if (wait_ms > MAX_WAIT + 1) begin
                    fail("pedestrian waited too long");
                    wait_ms = -1;
                end
            end else if (ped_request) begin
                wait_ms = 0;
            end
        end
    end

    task automatic ms(input int n);
        repeat (2 * n) @(negedge clk);
    endtask

    task automatic wait_lamps(input logic [5:0] l, input int limit);
        for (int i = 0; i < 2 * limit && lamps !== l; i++) @(negedge clk);
        if (lamps !== l) fail($sformatf("timeout waiting for %06b", l));
    endtask

    task automatic request;
        ped_request = 1;
        ms(1);
        ped_request = 0;
    endtask

    task automatic expect_range(input string what, input int got, lo, hi);
        if (got < lo || got > hi)
            fail($sformatf("%s = %0d, expected %0d..%0d", what, got, lo, hi));
    endtask

    task automatic serve(input string what, input int lo, hi);
        request();
        wait_lamps(L_YELLOW, MAX_GREEN + 10);
        ms(1);
        expect_range(what, last_held, lo, hi);
        wait_lamps(L_GREEN, MAX_WAIT + MAX_WALK);
    endtask

    task automatic directed;
        wait_lamps(L_GREEN, 2 * ALL_RED + 5);
        ms(3 * MAX_GREEN);
        if (lamps !== L_GREEN || mode != 5) fail("does not rest in green with no demand");

        gap_safe = 1;
        request();
        ms(2);
        if (lamps !== L_YELLOW) fail("no immediate change on empty road");
        wait_lamps(L_GREEN, MAX_WAIT);

        serve("early walk green", MIN_GREEN, MIN_GREEN + 2);

        gap_safe = 0;
        vehicle_present = 1;
        traffic_level = 1;
        green_target_ms = MIN_GREEN * 2;
        serve("adaptive green", 2 * MIN_GREEN, 2 * MIN_GREEN + 2);

        gap_safe = 1;
        traffic_level = 3;
        green_target_ms = 16'hFFFF;
        request();
        ms(2);
        if (mode != 3) fail("heavy mode not selected");
        wait_lamps(L_YELLOW, MAX_GREEN + 10);
        ms(1);
        expect_range("heavy green", last_held, MAX_GREEN, MAX_GREEN + 2);

        ped_on_crossing = 1;
        wait_lamps(L_CLEAR, MAX_WAIT + MAX_WALK);
        ms(1);
        expect_range("extended walk", last_held, MAX_WALK, MAX_WALK + 1);
        ped_on_crossing = 0;

        night = 1;
        request();
        ms(2);
        if (mode != 4) fail("night mode not selected");
        wait_lamps(L_WALK, MAX_WAIT + 5);
        night = 0;
        wait_lamps(L_GREEN, MAX_WAIT);

        sensor_fault = 1;
        repeat (3) begin
            wait_lamps(L_YELLOW, MAX_GREEN + 5);
            ms(1);
            expect_range("fallback green", last_held, MAX_GREEN, MAX_GREEN + 1);
            wait_lamps(L_CLEAR, MAX_WAIT);
            ms(1);
            expect_range("fallback walk", last_held, MIN_WALK, MIN_WALK + 1);
            if (mode != 6) fail("fallback mode not selected");
            wait_lamps(L_GREEN, MAX_WAIT);
        end
        sensor_fault = 0;
    endtask

    task automatic random_run;
        automatic int target = walks + CYCLES;
        while (walks < target && errors == 0) begin
            ped_request     = ($urandom_range(0, 3) == 0);
            ped_on_crossing = $urandom_range(0, 1);
            vehicle_present = $urandom_range(0, 1);
            traffic_level   = $urandom_range(0, 3);
            gap_safe        = ($urandom_range(0, 3) == 0);
            green_target_ms = $urandom_range(0, MAX_GREEN * 2);
            night           = $urandom_range(0, 1);
            sensor_fault    = ($urandom_range(0, 19) == 0);
            repeat ($urandom_range(1, 40)) @(negedge clk);
        end
    endtask

    task automatic inject_fault;
        ped_request = 0;
        sensor_fault = 0;
        wait_lamps(L_GREEN, MAX_WAIT + MAX_WALK);
        ms(2);
        monitor_on = 0;
        force dut.lamps_req = 6'b001_100;
        ms(1);
        release dut.lamps_req;
        if (!interlock_fault) fail("forced conflict did not trip the interlock");
        ms(3 * MAX_GREEN);
        if (!interlock_fault || mode != 6) fail("fault did not stay latched");
        if (lamps !== L_RED && lamps !== 6'd0) fail("not flashing red in fault");
        fault_reset = 1;
        ms(1);
        fault_reset = 0;
        wait_lamps(L_GREEN, 2 * ALL_RED + 5);
        if (interlock_fault) fail("no recovery after manual reset");
    endtask

    initial begin
        repeat (4) @(negedge clk);
        rst_n = 1;
        monitor_on = 1;
        directed();
        random_run();
        inject_fault();
        if (errors == 0)
            $display("PASS tb_traffic_controller: %0d walk cycles, longest wait %0d of %0d ms, scale 1/%0d",
                     walks, max_wait, MAX_WAIT, SCALE);
        else
            $display("FAIL tb_traffic_controller: %0d errors", errors);
        $finish;
    end

    initial begin
        #20s;
        $display("FAIL tb_traffic_controller: simulation timeout");
        $finish;
    end

endmodule
