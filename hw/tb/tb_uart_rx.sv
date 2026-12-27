`timescale 1ns / 1ps

module tb_uart_rx;

    localparam real BIT_NS = 1.0e9 / 256_000;

    logic       clk = 0;
    logic       rst_n = 0;
    logic       rxd = 1;
    logic [7:0] data;
    logic       valid;
    logic       frame_err;

    logic [7:0] exp_q[$];
    int         received = 0;
    int         line_errors = 0;
    int         errors = 0;

    always #5 clk = ~clk;

    uart_rx dut (.*);

    task automatic send(input logic [7:0] b, input real scale, input logic stop);
        rxd = 0;
        #(BIT_NS * scale);
        for (int i = 0; i < 8; i++) begin
            rxd = b[i];
            #(BIT_NS * scale);
        end
        rxd = stop;
        #(BIT_NS * scale);
        rxd = 1;
    endtask

    always @(posedge clk) begin
        if (rst_n && valid) begin
            received++;
            if (exp_q.size() == 0) begin
                errors++;
                $display("ERROR: unexpected byte %02h", data);
            end else begin
                automatic logic [7:0] e = exp_q.pop_front();
                if (data !== e) begin
                    errors++;
                    $display("ERROR: got %02h expected %02h", data, e);
                end
            end
        end
        if (rst_n && frame_err)
            line_errors++;
    end

    initial begin
        real scales[3] = '{1.0, 0.98, 1.02};
        #100 rst_n = 1;
        #1000;

        foreach (scales[s]) begin
            for (int b = 0; b < 256; b++) begin
                exp_q.push_back(b[7:0]);
                send(b[7:0], scales[s], 1'b1);
            end
            #(BIT_NS * 2);
        end

        rxd = 0;
        #(BIT_NS * 0.2);
        rxd = 1;
        #(BIT_NS * 12);

        send(8'h3C, 1.0, 1'b0);
        #(BIT_NS * 2);
        exp_q.push_back(8'hA5);
        send(8'hA5, 1.0, 1'b1);
        #(BIT_NS * 2);

        if (received != 769 || exp_q.size() != 0) begin
            errors++;
            $display("ERROR: received %0d bytes, expected 769", received);
        end
        if (line_errors != 1) begin
            errors++;
            $display("ERROR: %0d line errors, expected 1", line_errors);
        end
        if (errors == 0) $display("PASS tb_uart_rx: %0d bytes", received);
        else             $display("FAIL tb_uart_rx: %0d errors", errors);
        $finish;
    end

endmodule
