`timescale 1ns / 1ps
`default_nettype none

module uart_rx #(
    parameter integer CLK_HZ = 100_000_000,
    parameter integer BAUD   = 256_000
) (
    input  wire       clk,
    input  wire       rst_n,
    input  wire       rxd,
    output reg  [7:0] data,
    output reg        valid,
    output reg        frame_err
);

    localparam integer CLKS_PER_BIT = (CLK_HZ + BAUD / 2) / BAUD;
    localparam integer HALF_BIT     = CLKS_PER_BIT / 2;
    localparam integer CNT_W        = $clog2(CLKS_PER_BIT);

    localparam [1:0] S_IDLE  = 2'd0;
    localparam [1:0] S_START = 2'd1;
    localparam [1:0] S_DATA  = 2'd2;
    localparam [1:0] S_STOP  = 2'd3;

    (* ASYNC_REG = "TRUE" *) reg [1:0] sync;
    reg             rxd_q;
    reg [1:0]       state;
    reg [CNT_W-1:0] cnt;
    reg [2:0]       bit_idx;
    reg [7:0]       shift;

    wire rxd_s = sync[1];

    always @(posedge clk) begin
        if (!rst_n) begin
            sync  <= 2'b11;
            rxd_q <= 1'b1;
        end else begin
            sync  <= {sync[0], rxd};
            rxd_q <= rxd_s;
        end
    end

    always @(posedge clk) begin
        if (!rst_n) begin
            state     <= S_IDLE;
            cnt       <= {CNT_W{1'b0}};
            bit_idx   <= 3'd0;
            shift     <= 8'd0;
            data      <= 8'd0;
            valid     <= 1'b0;
            frame_err <= 1'b0;
        end else begin
            valid     <= 1'b0;
            frame_err <= 1'b0;

            case (state)
                S_IDLE: begin
                    cnt     <= {CNT_W{1'b0}};
                    bit_idx <= 3'd0;
                    if (rxd_q && !rxd_s)
                        state <= S_START;
                end

                S_START: begin
                    if (cnt == HALF_BIT - 1) begin
                        cnt   <= {CNT_W{1'b0}};
                        state <= rxd_s ? S_IDLE : S_DATA;
                    end else begin
                        cnt <= cnt + 1'b1;
                    end
                end

                S_DATA: begin
                    if (cnt == CLKS_PER_BIT - 1) begin
                        cnt     <= {CNT_W{1'b0}};
                        shift   <= {rxd_s, shift[7:1]};
                        bit_idx <= bit_idx + 1'b1;
                        if (bit_idx == 3'd7)
                            state <= S_STOP;
                    end else begin
                        cnt <= cnt + 1'b1;
                    end
                end

                S_STOP: begin
                    if (cnt == CLKS_PER_BIT - 1) begin
                        data      <= shift;
                        valid     <= rxd_s;
                        frame_err <= !rxd_s;
                        state     <= S_IDLE;
                    end else begin
                        cnt <= cnt + 1'b1;
                    end
                end
            endcase
        end
    end

endmodule

`default_nettype wire
