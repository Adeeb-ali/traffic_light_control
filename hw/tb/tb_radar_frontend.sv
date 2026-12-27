`timescale 1ns / 1ps

module tb_radar_frontend;

    localparam real BIT_NS = 1.0e9 / 256_000;

    logic        clk = 0;
    logic        rst_n = 0;
    logic        radar_rxd = 1;
    logic [2:0]  target_valid;
    logic [47:0] target_x, target_y, target_speed, target_res;
    logic        frame_valid;
    logic [31:0] frame_count;
    logic [15:0] error_count;

    always #5 clk = ~clk;

    radar_frontend dut (.*);
    radar_checker chk (.*);

    initial begin
        int fd, kind, b;
        fd = $fopen("stimulus.txt", "r");
        if (fd == 0) $fatal(1, "stimulus.txt not found");
        #100 rst_n = 1;
        #1000;

        while ($fscanf(fd, "%d %h", kind, b) == 2) begin
            if (kind == 2) begin
                #1_100_000;
            end else begin
                radar_rxd = 0;
                #BIT_NS;
                for (int i = 0; i < 8; i++) begin
                    radar_rxd = b[i];
                    #BIT_NS;
                end
                radar_rxd = (kind == 0);
                #BIT_NS;
                radar_rxd = 1;
                if (kind == 1) #BIT_NS;
            end
        end
        #(BIT_NS * 2);
        chk.finish_test("tb_radar_frontend");
    end

endmodule
