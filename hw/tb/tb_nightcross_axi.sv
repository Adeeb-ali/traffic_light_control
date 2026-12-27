`timescale 1ns / 1ps

module tb_nightcross_axi;

    localparam int CPM = 1000;

    logic        s_axi_aclk = 0, s_axi_aresetn = 0;
    logic [7:0]  s_axi_awaddr = 0, s_axi_araddr = 0;
    logic [2:0]  s_axi_awprot = 0, s_axi_arprot = 0;
    logic        s_axi_awvalid = 0, s_axi_wvalid = 0, s_axi_bready = 0;
    logic        s_axi_arvalid = 0, s_axi_rready = 0;
    logic [31:0] s_axi_wdata = 0;
    logic [3:0]  s_axi_wstrb = 4'hF;
    logic        s_axi_awready, s_axi_wready, s_axi_bvalid, s_axi_arready, s_axi_rvalid;
    logic [1:0]  s_axi_bresp, s_axi_rresp;
    logic [31:0] s_axi_rdata;
    logic        radar_rxd = 1, fan_en_b;
    int          errors = 0, checks = 0;

    always #5 s_axi_aclk = ~s_axi_aclk;

    nightcross_axi #(.CLKS_PER_MS(CPM)) dut (.*);

    task automatic check(input logic ok, input string msg);
        checks++;
        if (!ok) begin
            errors++;
            $display("ERROR: %s at %0t", msg, $time);
        end
    endtask

    task automatic wr(input logic [7:0] addr, input logic [31:0] data);
        @(negedge s_axi_aclk);
        s_axi_awaddr  = addr;
        s_axi_wdata   = data;
        s_axi_wvalid  = 1;
        repeat ($urandom_range(0, 2)) @(negedge s_axi_aclk);
        s_axi_awvalid = 1;
        #1;
        while (!(s_axi_awready && s_axi_wready)) begin
            @(negedge s_axi_aclk);
            #1;
        end
        @(negedge s_axi_aclk);
        s_axi_awvalid = 0;
        s_axi_wvalid  = 0;
        repeat ($urandom_range(0, 2)) @(negedge s_axi_aclk);
        s_axi_bready  = 1;
        while (!s_axi_bvalid) @(negedge s_axi_aclk);
        @(negedge s_axi_aclk);
        s_axi_bready  = 0;
    endtask

    task automatic rd(input logic [7:0] addr, output logic [31:0] data);
        @(negedge s_axi_aclk);
        s_axi_araddr  = addr;
        s_axi_arvalid = 1;
        #1;
        while (!s_axi_arready) begin
            @(negedge s_axi_aclk);
            #1;
        end
        @(negedge s_axi_aclk);
        s_axi_arvalid = 0;
        repeat ($urandom_range(0, 2)) @(negedge s_axi_aclk);
        while (!s_axi_rvalid) @(negedge s_axi_aclk);
        data = s_axi_rdata;
        s_axi_rready  = 1;
        @(negedge s_axi_aclk);
        s_axi_rready  = 0;
    endtask

    function automatic logic [15:0] raw(input int v);
        return (v >= 0) ? (16'h8000 | v[14:0]) : {1'b0, 15'(-v)};
    endfunction

    task automatic radar_frame(input int x, y, v);
        automatic logic [239:0] f = '0;
        f[31:0]    = 32'h0003FFAA;
        f[95:32]   = {16'd360, raw(v), raw(y), raw(x)};
        f[239:224] = 16'hCC55;
        for (int i = 0; i < 30; i++) wr(8'h80, {24'd0, f[8*i +: 8]});
    endtask

    initial begin
        logic [31:0] d;
        int y;
        repeat (5) @(negedge s_axi_aclk);
        s_axi_aresetn = 1;

        rd(8'h00, d);
        check(d == 32'h4E43_0001, "design ID");
        check(!fan_en_b, "fan must be on");
        for (int a = 8'h08; a <= 8'h18; a += 4) begin
            wr(a[7:0], 32'h0003_1234 ^ (a << 4));
            rd(a[7:0], d);
            check(d == ((32'h0003_1234 ^ (a << 4)) & (a == 8 ? 32'h7FFFF : 32'hFFFF_FFFF)), "register readback");
        end

        wr(8'h08, 32'h4_0000 | 457);
        wr(8'h0C, {16'sd1000, -16'sd1000});
        wr(8'h10, {16'sd2500, 16'sd1500});
        wr(8'h14, {16'sd1000, -16'sd1000});
        wr(8'h18, {16'sd1499, 16'sd300});

        for (y = 3000; y > 2000; y -= 100) begin
            radar_frame(0, y, -80);
            #1_300_000;
        end
        rd(8'h8C, d);
        check(d == 10, "radar relay frame count");
        rd(8'h88, d);
        check(d[31:16] == 0, "radar relay errors");
        rd(8'h84, d);
        check(d[29:27] == 3'b001, "relayed person not tracked");
        rd(8'h98, d);
        check(d == {16'd2100, 16'd0}, "track position");

        wr(8'h40, {8'd77, 2'd0, 11'd360, 11'd280});
        wr(8'h60, {16'd300, 16'd2000});
        wr(8'h20, 32'h0000_0101);
        rd(8'h90, d);
        check(d == 0, "box used before the frame was applied");
        wr(8'h04, 32'h1);
        repeat (300) @(negedge s_axi_aclk);
        rd(8'h90, d);
        check(d[1:0] == 2'd1, "fusion result");
        rd(8'hA4, d);
        check(d[31:16] == 2100 && $signed(d[15:0]) == -80, "person distance and speed");
        rd(8'h84, d);
        check(d[22:19] == 1 && d[12], "vehicle count and pedestrian request");
        rd(8'hB0, d);
        check(d == 11, "fusion count");

        for (int i = 0; i < 520; i++) wr(8'h80, 32'h11);
        rd(8'h80, d);
        check(d <= 512 && d > 400, "FIFO limit");

        if (errors == 0) $display("PASS tb_nightcross_axi: %0d checks", checks);
        else             $display("FAIL tb_nightcross_axi: %0d errors", errors);
        $finish;
    end

    initial begin
        #200ms;
        $display("FAIL tb_nightcross_axi: simulation timeout");
        $finish;
    end

endmodule
