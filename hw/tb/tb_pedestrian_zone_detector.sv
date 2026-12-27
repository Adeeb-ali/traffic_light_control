`timescale 1ns / 1ps

module tb_pedestrian_zone_detector;

    logic        clk = 0, rst_n = 0, start = 0;
    logic [63:0] waiting_rect = 0, crossing_rect = 0;
    logic [2:0]  track_valid = 0;
    logic [47:0] track_x = 0, track_y = 0, track_speed = 0;
    logic [2:0]  waiting, crossing, approaching;
    logic        done;
    int          sfd, efd, frames = 0, flags = 0, errors = 0;

    always #5 clk = ~clk;

    pedestrian_zone_detector dut (.*);

    function automatic int next(input int fd);
        int value;
        if ($fscanf(fd, "%d", value) != 1) $fatal(1, "short vector file");
        return value;
    endfunction

    initial begin
        int first, w, c, a, clks;
        sfd = $fopen("stimulus.txt", "r");
        efd = $fopen("expected.txt", "r");
        if (sfd == 0 || efd == 0) $fatal(1, "vector files not found");
        repeat (3) @(negedge clk);
        rst_n = 1;

        while ($fscanf(sfd, "%d", first) == 1) begin
            waiting_rect[15:0] = first;
            for (int i = 1; i < 4; i++) waiting_rect[16*i +: 16] = next(sfd);
            for (int i = 0; i < 4; i++) crossing_rect[16*i +: 16] = next(sfd);
            for (int i = 0; i < 3; i++) begin
                track_valid[i]          = next(sfd);
                track_x[16*i +: 16]     = next(sfd);
                track_y[16*i +: 16]     = next(sfd);
                track_speed[16*i +: 16] = next(sfd);
            end
            start = 1;
            @(negedge clk);
            start = 0;
            for (clks = 0; clks < 30 && !done; clks++) @(negedge clk);
            if (!done) errors++;
            for (int i = 0; i < 3; i++) begin
                w = next(efd);
                c = next(efd);
                a = next(efd);
                flags += w + c + a;
                if ({waiting[i], crossing[i], approaching[i]} !== {w[0], c[0], a[0]}) begin
                    errors++;
                    if (errors < 10) $display("ERROR: frame %0d track %0d", frames, i);
                end
            end
            frames++;
        end

        if (errors == 0 && frames > 0)
            $display("PASS tb_pedestrian_zone_detector: %0d frames, %0d flags set", frames, flags);
        else
            $display("FAIL tb_pedestrian_zone_detector: %0d errors", errors);
        $finish;
    end

endmodule
