`timescale 1ns / 1ps
`default_nettype none

// HLK-LD2450 frame: AA FF 03 00 | 3 x {x, y, speed, resolution} | 55 CC
module radar_parser #(
    parameter integer TIMEOUT_CLKS = 100_000
) (
    input  wire        clk,
    input  wire        rst_n,
    input  wire [7:0]  rx_data,
    input  wire        rx_valid,
    input  wire        rx_err,
    output reg  [2:0]  target_valid,
    output reg  [47:0] target_x,
    output reg  [47:0] target_y,
    output reg  [47:0] target_speed,
    output reg  [47:0] target_res,
    output reg         frame_valid,
    output reg  [31:0] frame_count,
    output reg  [15:0] error_count
);

    localparam integer TMO_W = $clog2(TIMEOUT_CLKS + 1);

    localparam [4:0] IDX_PAYLOAD = 5'd4;
    localparam [4:0] IDX_TAIL0   = 5'd28;
    localparam [4:0] IDX_TAIL1   = 5'd29;

    reg [4:0]       idx;
    reg [191:0]     payload;
    reg [TMO_W-1:0] idle_cnt;
    reg [7:0]       expected;

    wire timeout    = (idle_cnt == TIMEOUT_CLKS);
    wire in_payload = (idx >= IDX_PAYLOAD) && (idx < IDX_TAIL0);
    wire in_frame   = (idx >= IDX_PAYLOAD);
    wire match      = in_payload || (rx_data == expected);

    // Sign-magnitude, bit 15 set means positive.
    function [15:0] to_signed;
        input [15:0] raw;
        to_signed = raw[15] ? {1'b0, raw[14:0]} : (~{1'b0, raw[14:0]} + 16'd1);
    endfunction

    always @(*) begin
        case (idx)
            5'd0:      expected = 8'hAA;
            5'd1:      expected = 8'hFF;
            5'd2:      expected = 8'h03;
            5'd3:      expected = 8'h00;
            IDX_TAIL0: expected = 8'h55;
            default:   expected = 8'hCC;
        endcase
    end

    always @(posedge clk) begin
        if (!rst_n)
            idle_cnt <= {TMO_W{1'b0}};
        else if (rx_valid || rx_err || idx == 5'd0 || timeout)
            idle_cnt <= {TMO_W{1'b0}};
        else
            idle_cnt <= idle_cnt + 1'b1;
    end

    always @(posedge clk) begin
        if (rx_valid && in_payload)
            payload <= {rx_data, payload[191:8]};
    end

    always @(posedge clk) begin
        if (!rst_n) begin
            idx         <= 5'd0;
            frame_valid <= 1'b0;
            frame_count <= 32'd0;
            error_count <= 16'd0;
        end else begin
            frame_valid <= 1'b0;

            if (rx_err || (timeout && !rx_valid)) begin
                idx <= 5'd0;
                if (in_frame && !(&error_count))
                    error_count <= error_count + 1'b1;
            end else if (rx_valid) begin
                if (!match) begin
                    idx <= (rx_data == 8'hAA) ? 5'd1 : 5'd0;
                    if (in_frame && !(&error_count))
                        error_count <= error_count + 1'b1;
                end else if (idx == IDX_TAIL1) begin
                    idx         <= 5'd0;
                    frame_valid <= 1'b1;
                    frame_count <= frame_count + 1'b1;
                end else begin
                    idx <= idx + 1'b1;
                end
            end
        end
    end

    genvar i;
    generate
        for (i = 0; i < 3; i = i + 1) begin : g_target
            wire [63:0] slot = payload[64*i +: 64];

            always @(posedge clk) begin
                if (!rst_n) begin
                    target_valid[i]          <= 1'b0;
                    target_x[16*i +: 16]     <= 16'd0;
                    target_y[16*i +: 16]     <= 16'd0;
                    target_speed[16*i +: 16] <= 16'd0;
                    target_res[16*i +: 16]   <= 16'd0;
                end else if (rx_valid && !rx_err && idx == IDX_TAIL1 && match) begin
                    target_valid[i]          <= |slot;
                    target_x[16*i +: 16]     <= to_signed(slot[15:0]);
                    target_y[16*i +: 16]     <= to_signed(slot[31:16]);
                    target_speed[16*i +: 16] <= to_signed(slot[47:32]);
                    target_res[16*i +: 16]   <= slot[63:48];
                end
            end
        end
    endgenerate

endmodule

`default_nettype wire
