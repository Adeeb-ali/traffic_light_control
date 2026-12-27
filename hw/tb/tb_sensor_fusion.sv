`timescale 1ns / 1ps

module tb_sensor_fusion;

    logic        clk = 0, rst_n = 0, start = 0;
    logic [15:0] focal_px = 0;
    logic        mirror = 0, night = 0;
    logic [2:0]  track_valid = 0, track_coasting = 0;
    logic [47:0] track_x = 0, track_y = 0, track_speed = 0;
    logic [7:0]  box_valid = 0;
    logic [87:0] box_left = 0, box_right = 0;
    logic [63:0] box_conf = 0;
    logic [5:0]  person_source;
    logic [8:0]  person_box;
    logic [47:0] person_distance, person_speed;
    logic [23:0] person_conf;
    logic [7:0]  camera_only;
    logic        done;
    int          sfd, efd, frames = 0, errors = 0, max_clks = 0;
    int          sources[3] = '{0, 0, 0};

    always #5 clk = ~clk;

    sensor_fusion dut (.*);

    function automatic int next(input int fd);
        int value;
        if ($fscanf(fd, "%d", value) != 1) $fatal(1, "short vector file");
        return value;
    endfunction

    initial begin
        int first, src, box, range_mm, spd, conf, mask, clks;
        sfd = $fopen("stimulus.txt", "r");
        efd = $fopen("expected.txt", "r");
        if (sfd == 0 || efd == 0) $fatal(1, "vector files not found");
        repeat (3) @(negedge clk);
        rst_n = 1;

        while ($fscanf(sfd, "%d", first) == 1) begin
            focal_px = first;
            mirror   = next(sfd);
            night    = next(sfd);
            for (int i = 0; i < 3; i++) begin
                track_valid[i]          = next(sfd);
                track_coasting[i]       = next(sfd);
                track_x[16*i +: 16]     = next(sfd);
                track_y[16*i +: 16]     = next(sfd);
                track_speed[16*i +: 16] = next(sfd);
            end
            for (int i = 0; i < 8; i++) begin
                box_valid[i]          = next(sfd);
                box_left[11*i +: 11]  = next(sfd);
                box_right[11*i +: 11] = next(sfd);
                box_conf[8*i +: 8]    = next(sfd);
            end
            start = 1;
            @(negedge clk);
            start = 0;
            for (clks = 1; clks < 400 && !done; clks++) @(negedge clk);
            if (!done) errors++;
            if (clks > max_clks) max_clks = clks;
            for (int i = 0; i < 3; i++) begin
                src  = next(efd);
                box  = next(efd);
                range_mm = next(efd);
                spd  = next(efd);
                conf = next(efd);
                sources[src]++;
                if (person_source[2*i +: 2] !== src[1:0] || person_box[3*i +: 3] !== box[2:0] ||
                    person_distance[16*i +: 16] !== range_mm[15:0] ||
                    person_speed[16*i +: 16] !== spd[15:0] || person_conf[8*i +: 8] !== conf[7:0]) begin
                    errors++;
                    if (errors < 10) $display("ERROR: frame %0d track %0d mismatch", frames, i);
                end
            end
            mask = next(efd);
            if (camera_only !== mask[7:0]) begin
                errors++;
                if (errors < 10) $display("ERROR: frame %0d camera mask", frames);
            end
            frames++;
        end

        if (max_clks > 200) begin
            errors++;
            $display("ERROR: latency %0d clocks exceeds 2 us", max_clks);
        end
        if (errors == 0 && frames > 0)
            $display("PASS tb_sensor_fusion: %0d frames, %0d fused, %0d radar-only, %0d clocks max",
                     frames, sources[1], sources[2], max_clks);
        else
            $display("FAIL tb_sensor_fusion: %0d errors", errors);
        $finish;
    end

endmodule
