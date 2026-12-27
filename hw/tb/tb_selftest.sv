`timescale 1ns / 1ps

module tb_selftest #(
    parameter int NUM_EVENTS = 1,
    parameter int NUM_FRAMES = 1,
    parameter int NUM_ERRORS = 0
);

    logic clk = 0;
    logic rst_n = 0;
    logic corrupt = 0, fast = 1, inject = 0, fault_reset = 0;
    logic [31:0] frames_ok, frames_bad, passes, ms_count, walk_count;
    logic [15:0] passes_bad, conflicts, bad_steps;
    logic [5:0]  lamps;
    logic [2:0]  phase, mode;
    logic        interlock_fault;
    int          errors = 0;
    int          walks;

    always #10 clk = ~clk;

    radar_selftest #(
        .NUM_EVENTS(NUM_EVENTS), .NUM_FRAMES(NUM_FRAMES), .NUM_ERRORS(NUM_ERRORS)
    ) u_radar (.*);
    traffic_selftest #(.CLKS_PER_FAST(2)) u_traffic (.*);

    task automatic check(input logic ok, input string msg);
        if (!ok) begin
            errors++;
            $display("ERROR: %s", msg);
        end
    endtask

    initial begin
        #200 rst_n = 1;
        wait (passes == 2);
        check(frames_ok == 2 * NUM_FRAMES, "frame count");
        check(frames_bad == 0 && passes_bad == 0, "false radar failure");
        check(walk_count > 0, "no walk phase");
        check(conflicts == 0 && bad_steps == 0 && !interlock_fault, "false traffic failure");

        corrupt = 1;
        inject = 1;
        #1000 inject = 0;
        check(interlock_fault, "injected conflict not caught");
        wait (passes == 3);
        check(frames_bad > 0, "corrupted data not detected");
        check(interlock_fault && conflicts == 0, "fault not latched");
        wait (lamps == 6'd0);
        #100 fault_reset = 1;
        #1000 fault_reset = 0;
        check(!interlock_fault, "fault did not clear");
        walks = walk_count;
        wait (walk_count == walks + 2);
        check(bad_steps == 0 && conflicts == 0, "bad sequence after fault reset");

        if (errors == 0) $display("PASS tb_selftest: %0d frames, %0d walks", frames_ok, walk_count);
        else             $display("FAIL tb_selftest: %0d errors", errors);
        $finish;
    end

endmodule
