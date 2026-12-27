`timescale 1ns / 1ps

module tb_radar_target_filter;

    logic        clk = 0;
    logic        rst_n = 0;
    logic        frame_valid = 0;
    logic [2:0]  target_valid = 0;
    logic [47:0] target_x = 0, target_y = 0, target_speed = 0;
    logic [2:0]  track_valid, track_coasting;
    logic [47:0] track_x, track_y, track_speed;
    logic        update;
    int          frames = 0, confirmed = 0, errors = 0;

    always #5 clk = ~clk;

    radar_target_filter dut (.*);

    initial begin
        int sfd, efd, v, c, x, y, s, wait_clks;
        sfd = $fopen("stimulus.txt", "r");
        efd = $fopen("expected.txt", "r");
        if (sfd == 0 || efd == 0) $fatal(1, "vector files not found");
        repeat (3) @(negedge clk);
        rst_n = 1;

        while ($fscanf(sfd, "%d %d %d %d", v, x, y, s) == 4) begin
            for (int i = 0; i < 3; i++) begin
                if (i > 0 && $fscanf(sfd, "%d %d %d %d", v, x, y, s) != 4)
                    $fatal(1, "short stimulus line");
                target_valid[i]         = v[0];
                target_x[16*i +: 16]     = x[15:0];
                target_y[16*i +: 16]     = y[15:0];
                target_speed[16*i +: 16] = s[15:0];
            end
            frame_valid = 1;
            @(negedge clk);
            frame_valid = 0;
            wait_clks = 0;
            while (!update && wait_clks < 20) begin
                @(negedge clk);
                wait_clks++;
            end
            if (!update || wait_clks > 12) begin
                errors++;
                $display("ERROR: frame %0d latency %0d", frames, wait_clks);
            end
            for (int i = 0; i < 3; i++) begin
                if ($fscanf(efd, "%d %d %d %d %d", v, c, x, y, s) != 5)
                    $fatal(1, "short expected file");
                if (track_valid[i] !== v[0] || track_coasting[i] !== c[0] ||
                    track_x[16*i +: 16] !== x[15:0] || track_y[16*i +: 16] !== y[15:0] ||
                    track_speed[16*i +: 16] !== s[15:0]) begin
                    errors++;
                    if (errors < 10) $display("ERROR: frame %0d track %0d mismatch", frames, i);
                end
                confirmed += v;
            end
            frames++;
            @(negedge clk);
        end

        if (errors == 0 && frames > 0 && confirmed > 0)
            $display("PASS tb_radar_target_filter: %0d frames, %0d confirmed tracks", frames, confirmed);
        else
            $display("FAIL tb_radar_target_filter: %0d errors in %0d frames", errors, frames);
        $finish;
    end

endmodule
