`timescale 1ns / 1ps

module radar_checker (
    input logic        clk,
    input logic        rst_n,
    input logic [2:0]  target_valid,
    input logic [47:0] target_x,
    input logic [47:0] target_y,
    input logic [47:0] target_speed,
    input logic [47:0] target_res,
    input logic        frame_valid,
    input logic [31:0] frame_count,
    input logic [15:0] error_count
);

    int fd;
    int frames = 0;
    int errors = 0;

    initial begin
        fd = $fopen("expected.txt", "r");
        if (fd == 0) $fatal(1, "expected.txt not found");
    end

    always @(negedge clk) begin
        if (rst_n && frame_valid) begin
            for (int i = 0; i < 3; i++) begin
                automatic int v, x, y, s, r;
                if ($fscanf(fd, "%d %d %d %d %d", v, x, y, s, r) != 5) begin
                    errors++;
                    $display("ERROR: unexpected frame %0d", frames);
                end else if (target_valid[i] !== v[0] ||
                             target_x[16*i +: 16] !== x[15:0] ||
                             target_y[16*i +: 16] !== y[15:0] ||
                             target_speed[16*i +: 16] !== s[15:0] ||
                             target_res[16*i +: 16] !== r[15:0]) begin
                    errors++;
                    $display("ERROR: frame %0d target %0d mismatch", frames, i);
                end
            end
            frames++;
        end
    end

    task automatic finish_test(input string name);
        int sfd, exp_frames, exp_errors;
        sfd = $fopen("summary.txt", "r");
        if (sfd == 0 || $fscanf(sfd, "%d %d", exp_frames, exp_errors) != 2)
            $fatal(1, "summary.txt not readable");
        if (frames != exp_frames || frame_count !== exp_frames) begin
            errors++;
            $display("ERROR: %0d frames, expected %0d", frames, exp_frames);
        end
        if (error_count !== exp_errors[15:0]) begin
            errors++;
            $display("ERROR: error_count %0d, expected %0d", error_count, exp_errors);
        end
        if (errors == 0)
            $display("PASS %s: %0d frames, %0d rejected", name, frames, exp_errors);
        else
            $display("FAIL %s: %0d errors", name, errors);
        $finish;
    endtask

endmodule
