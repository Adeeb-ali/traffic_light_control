`timescale 1ns / 1ps
`default_nettype none

module traffic_selftest #(
    parameter integer CLKS_PER_MS   = 50_000,
    parameter integer CLKS_PER_FAST = 50
) (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        fast,
    input  wire        inject,
    input  wire        fault_reset,
    output wire [5:0]  lamps,
    output wire [2:0]  phase,
    output wire [2:0]  mode,
    output wire        interlock_fault,
    output reg  [31:0] ms_count,
    output reg  [31:0] walk_count,
    output reg  [15:0] conflicts,
    output reg  [15:0] bad_steps
);

    localparam integer DIV_W = $clog2(CLKS_PER_MS);

    localparam [5:0] L_GREEN  = 6'b001_001;
    localparam [5:0] L_YELLOW = 6'b010_001;
    localparam [5:0] L_RED    = 6'b100_001;
    localparam [5:0] L_WALK   = 6'b100_100;
    localparam [5:0] L_CLEAR  = 6'b100_010;

    reg  [DIV_W-1:0] div;
    reg              tick;
    reg  [31:0]      lfsr;
    reg  [7:0]       hold_cnt;
    reg  [31:0]      stim;
    wire [5:0]       lamps_req;
    wire [5:0]       lamps_guarded = inject ? 6'b001_100 : lamps_req;

    wire [DIV_W-1:0] div_last = fast ? CLKS_PER_FAST - 1 : CLKS_PER_MS - 1;

    always @(posedge clk) begin
        if (!rst_n) begin
            div  <= {DIV_W{1'b0}};
            tick <= 1'b0;
        end else begin
            tick <= (div >= div_last);
            div  <= (div >= div_last) ? {DIV_W{1'b0}} : div + 1'b1;
        end
    end

    always @(posedge clk) begin
        if (!rst_n) begin
            lfsr     <= 32'h1ACE_B00C;
            hold_cnt <= 8'd0;
            stim     <= 32'd0;
        end else if (tick) begin
            lfsr     <= {lfsr[30:0], lfsr[31] ^ lfsr[21] ^ lfsr[1] ^ lfsr[0]};
            hold_cnt <= hold_cnt + 8'd1;
            if (hold_cnt == 8'd0)
                stim <= lfsr;
        end
    end

    traffic_state_machine u_state_machine (
        .clk             (clk),
        .rst_n           (rst_n),
        .tick_ms         (tick),
        .ped_request     (stim[1:0] == 2'd0),
        .ped_on_crossing (stim[2]),
        .vehicle_present (stim[3]),
        .traffic_level   (stim[5:4]),
        .gap_safe        (stim[7:6] == 2'd0),
        .green_target_ms (stim[23:8]),
        .night           (stim[24]),
        .sensor_fault    (stim[31:27] == 5'd0),
        .interlock_fault (interlock_fault),
        .lamps           (lamps_req),
        .phase           (phase),
        .mode            (mode),
        .ped_pending     ()
    );

    safety_interlock u_interlock (
        .clk         (clk),
        .rst_n       (rst_n),
        .tick_ms     (tick),
        .fault_reset (fault_reset),
        .lamps_in    (lamps_guarded),
        .lamps_out   (lamps),
        .fault       (interlock_fault)
    );

    reg  [5:0] cur;
    reg        red_after_clear;
    reg        legal;
    reg        fault_q;

    always @(*) begin
        case (cur)
            L_GREEN:  legal = (lamps == L_YELLOW);
            L_YELLOW: legal = (lamps == L_RED);
            L_WALK:   legal = (lamps == L_CLEAR);
            L_CLEAR:  legal = (lamps == L_RED);
            L_RED:    legal = (lamps == (red_after_clear ? L_GREEN : L_WALK));
            default:  legal = 1'b0;
        endcase
    end

    always @(posedge clk) begin
        if (!rst_n) begin
            cur             <= L_RED;
            red_after_clear <= 1'b1;
            ms_count        <= 32'd0;
            walk_count      <= 32'd0;
            conflicts       <= 16'd0;
            bad_steps       <= 16'd0;
            fault_q         <= 1'b0;
        end else begin
            fault_q <= interlock_fault;
            if (tick)
                ms_count <= ms_count + 32'd1;
            if ((|lamps[4:3]) && (|lamps[2:1]) && !(&conflicts))
                conflicts <= conflicts + 16'd1;

            if (interlock_fault || fault_q) begin
                cur             <= L_RED;
                red_after_clear <= 1'b1;
            end else if (lamps != cur) begin
                cur             <= lamps;
                red_after_clear <= (cur == L_CLEAR);
                if (lamps == L_WALK)
                    walk_count <= walk_count + 32'd1;
                if (!legal && !(&bad_steps))
                    bad_steps <= bad_steps + 16'd1;
            end
        end
    end

endmodule

`default_nettype wire
