`timescale 1ns / 1ps
`default_nettype none

module uart_tx #(
    parameter integer CLK_HZ = 50_000_000,
    parameter integer BAUD   = 256_000
) (
    input  wire       clk,
    input  wire       rst_n,
    input  wire [7:0] data,
    input  wire       stop_bit,
    input  wire       start,
    output wire       txd,
    output wire       busy
);

    localparam integer CLKS_PER_BIT = (CLK_HZ + BAUD / 2) / BAUD;
    localparam integer CNT_W        = $clog2(CLKS_PER_BIT);

    reg [10:0]      shift;
    reg [3:0]       bits_left;
    reg [CNT_W-1:0] cnt;

    assign txd  = shift[0];
    assign busy = (bits_left != 4'd0);

    // The trailing idle bit guarantees a falling edge after a forced stop-bit error.
    always @(posedge clk) begin
        if (!rst_n) begin
            shift     <= 11'h7FF;
            bits_left <= 4'd0;
            cnt       <= {CNT_W{1'b0}};
        end else if (!busy) begin
            cnt <= {CNT_W{1'b0}};
            if (start) begin
                shift     <= {1'b1, stop_bit, data, 1'b0};
                bits_left <= 4'd11;
            end
        end else if (cnt == CLKS_PER_BIT - 1) begin
            cnt       <= {CNT_W{1'b0}};
            shift     <= {1'b1, shift[10:1]};
            bits_left <= bits_left - 4'd1;
        end else begin
            cnt <= cnt + 1'b1;
        end
    end

endmodule

`default_nettype wire
