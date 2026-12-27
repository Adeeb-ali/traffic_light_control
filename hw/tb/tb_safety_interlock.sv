`timescale 1ns / 1ps

module tb_safety_interlock;

    localparam int MIN_MS[6] = '{10, 3, 2, 7, 4, 2};
    localparam logic [5:0] SEQ[6] = '{6'b001_001, 6'b010_001, 6'b100_001,
                                      6'b100_100, 6'b100_010, 6'b100_001};
    localparam logic [5:0] ALL_RED = 6'b100_001;

    logic       clk = 0;
    logic       rst_n = 0;
    logic       tick_ms = 1;
    logic       fault_reset = 0;
    logic [5:0] lamps_in = ALL_RED;
    logic [5:0] lamps_out;
    logic       fault;
    int         errors = 0;
    int         checks = 0;
    int         trips = 0;

    always #5 clk = ~clk;

    safety_interlock #(
        .MIN_GREEN_MS(10), .MIN_YELLOW_MS(3), .MIN_ALL_RED_MS(2),
        .MIN_WALK_MS(7), .MIN_CLEAR_MS(4), .FLASH_HALF_MS(5)
    ) dut (.*);

    always @(negedge clk) begin
        if (rst_n && (|lamps_out[4:3]) && (|lamps_out[2:1])) begin
            errors++;
            $display("ERROR: conflicting output %06b", lamps_out);
        end
    end

    task automatic check(input logic cond, input string msg);
        checks++;
        if (!cond) begin
            errors++;
            $display("ERROR: %s", msg);
        end
    endtask

    task automatic hold(input logic [5:0] lamps, input int cycles);
        lamps_in = lamps;
        repeat (cycles) @(negedge clk);
    endtask

    task automatic goto_state(input int target);
        rst_n = 0;
        hold(ALL_RED, 2);
        rst_n = 1;
        hold(ALL_RED, MIN_MS[5]);
        for (int s = 0; s < target; s++)
            hold(SEQ[s], MIN_MS[s]);
        if (target < 5) hold(SEQ[target], 1);
        else            hold(SEQ[5], 1);
    endtask

    initial begin
        @(negedge clk);

        for (int s = 0; s < 6; s++) begin
            for (int p = 0; p < 64; p++) begin
                automatic logic legal = (p[5:0] == SEQ[s]) || (p[5:0] == SEQ[(s + 1) % 6]);
                goto_state(s);
                hold(SEQ[s], MIN_MS[s] - 1);
                check(!fault, $sformatf("trip on legal sequence, state %0d", s));
                hold(p[5:0], 1);
                check(fault == !legal, $sformatf("state %0d pattern %06b fault=%b", s, p[5:0], fault));
                check(lamps_out == (legal ? p[5:0] : ALL_RED),
                      $sformatf("state %0d pattern %06b out=%06b", s, p[5:0], lamps_out));
                if (!legal) trips++;
            end

            goto_state(s);
            hold(SEQ[s], MIN_MS[s] - 2);
            hold(SEQ[(s + 1) % 6], 1);
            check(fault, $sformatf("state %0d left 1 ms early without a trip", s));
            trips++;
        end

        begin
            automatic int lit = 0, dark = 0;
            hold(ALL_RED, 2);
            repeat (100) begin
                @(negedge clk);
                if (lamps_out == ALL_RED) lit++;
                else if (lamps_out == 0)  dark++;
            end
            check(fault, "fault did not stay latched");
            check(lit == 50 && dark == 50, $sformatf("flash duty %0d/%0d", lit, dark));

            fault_reset = 1;
            hold(SEQ[0], 3);
            check(fault, "fault cleared while green was requested");
            hold(ALL_RED, 1);
            fault_reset = 0;
            check(!fault, "manual reset did not clear the fault");
            hold(ALL_RED, MIN_MS[5]);
            hold(SEQ[0], 2);
            check(!fault && lamps_out == SEQ[0], "no recovery to green after reset");
        end

        if (errors == 0) $display("PASS tb_safety_interlock: %0d checks, %0d trips", checks, trips);
        else             $display("FAIL tb_safety_interlock: %0d errors", errors);
        $finish;
    end

endmodule
