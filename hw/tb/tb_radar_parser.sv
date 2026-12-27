`timescale 1ns / 1ps

module tb_radar_parser;

    localparam int TIMEOUT_CLKS = 64;

    logic        clk = 0;
    logic        rst_n = 0;
    logic [7:0]  rx_data = 0;
    logic        rx_valid = 0;
    logic        rx_err = 0;
    logic [2:0]  target_valid;
    logic [47:0] target_x, target_y, target_speed, target_res;
    logic        frame_valid;
    logic [31:0] frame_count;
    logic [15:0] error_count;

    always #5 clk = ~clk;

    radar_parser #(.TIMEOUT_CLKS(TIMEOUT_CLKS)) dut (.*);
    radar_checker chk (.*);

    initial begin
        int fd, kind, b;
        fd = $fopen("stimulus.txt", "r");
        if (fd == 0) $fatal(1, "stimulus.txt not found");
        repeat (5) @(posedge clk);
        rst_n <= 1;
        @(posedge clk);

        while ($fscanf(fd, "%d %h", kind, b) == 2) begin
            if (kind == 2) begin
                repeat (TIMEOUT_CLKS + 5) @(posedge clk);
            end else begin
                rx_data  <= b[7:0];
                rx_valid <= (kind == 0);
                rx_err   <= (kind == 1);
                @(posedge clk);
                rx_valid <= 0;
                rx_err   <= 0;
                repeat ($urandom_range(0, 6)) @(posedge clk);
            end
        end
        repeat (10) @(posedge clk);
        chk.finish_test("tb_radar_parser");
    end

endmodule
