`timescale 1ns / 1ps

module tb_system_monitor;

    localparam int LIMIT[3]   = '{50, 50, 100};
    localparam int RECOVER    = 200;

    logic        clk = 0, rst_n = 0, tick_ms = 0;
    logic        radar_frame = 0, camera_frame = 0, arm_heartbeat = 0, interlock_fault = 0;
    logic [3:0]  fault_code;
    logic        sensor_fault;
    logic [15:0] fault_count;
    logic [2:0]  alive = 0;
    int          errors = 0, checks = 0, count0;

    always #5 clk = ~clk;
    always @(negedge clk) tick_ms = ~tick_ms;

    system_monitor #(
        .RADAR_TIMEOUT_MS(50), .CAMERA_TIMEOUT_MS(50), .ARM_TIMEOUT_MS(100), .RECOVER_MS(200)
    ) dut (.*);

    initial forever begin
        repeat (60) @(negedge clk);
        {arm_heartbeat, camera_frame, radar_frame} = alive;
        @(negedge clk);
        {arm_heartbeat, camera_frame, radar_frame} = 3'b000;
    end

    task automatic check(input logic ok, input string msg);
        checks++;
        if (!ok) begin
            errors++;
            $display("ERROR: %s at %0t", msg, $time);
        end
    endtask

    task automatic ms(input int n);
        repeat (2 * n) @(negedge clk);
    endtask

    initial begin
        ms(3);
        rst_n = 1;
        ms(400);
        check(fault_code == 4'b0111 && sensor_fault, "sources must start as failed");
        check(fault_count == 0, "startup counted as a fault");

        alive = 3'b111;
        ms(RECOVER - 20);
        check(fault_code == 4'b0111, "fault cleared too early");
        ms(80);
        check(fault_code == 0 && !sensor_fault, "no recovery");
        ms(1000);
        check(fault_code == 0 && fault_count == 0, "false fault while healthy");

        for (int s = 0; s < 3; s++) begin
            count0 = fault_count;
            alive[s] = 0;
            ms(LIMIT[s] - 35);
            check(fault_code == 0, $sformatf("source %0d failed too early", s));
            ms(45);
            check(fault_code == (4'b0001 << s) && sensor_fault, $sformatf("source %0d not detected", s));
            check(fault_count == count0 + 1, "fault not counted once");
            alive[s] = 1;
            ms(RECOVER - 20);
            check(sensor_fault, "recovered too early");
            ms(80);
            check(!sensor_fault, $sformatf("source %0d did not recover", s));
        end

        interlock_fault = 1;
        ms(1);
        check(fault_code == 4'b1000 && !sensor_fault, "interlock fault code");
        interlock_fault = 0;

        if (errors == 0) $display("PASS tb_system_monitor: %0d checks", checks);
        else             $display("FAIL tb_system_monitor: %0d errors", errors);
        $finish;
    end

endmodule
