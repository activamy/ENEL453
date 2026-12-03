`timescale 1ns / 1ps
//==============================================================================
// Testbench: tb_i_controller
//
// Purpose
//   Pass/fail testbench for i_controller (with registered sum_q and i_action).
//
// Tests Included
//   Case 1: Synchronous reset clears integrator sum and i_action to 0
//   Case 2: Non-sample_tick clock cycles do not advance accumulation
//   Case 3: Normal integral accumulation and arithmetic right-shift scaling
//   Case 4: Conditional anti-windup freeze when past_limit=1 and windup enabled
//   Case 5: Anti-windup disabled (antiwindup_disable=1) allows going past limit
//   Case 6: Arm switch off (!arm) clears integrator sum to 0
//   Case 7: Zero integral gain (ki == 0) clears integrator sum to 0
//   Case 8: Positive and negative accumulator saturation clamping (ACC_MAX / ACC_MIN)
//==============================================================================

module tb_i_controller;
    import disk_pkg::*;

    localparam int IN_WIDTH   = POSITION_WIDTH + 1;
    localparam int KI_WIDTH   = KP_WIDTH;
    localparam int SHIFT_BITS = 5;
    localparam int ACC_WIDTH  = 21;
    localparam int OUT_WIDTH  = COMMAND_WIDTH + 2;

    localparam logic signed [ACC_WIDTH-1:0] ACC_MAX =
        ACC_WIDTH'((32'(1) << (ACC_WIDTH - 1)) - 1);
    localparam logic signed [ACC_WIDTH-1:0] ACC_MIN =
        -(ACC_WIDTH'(32'(1) << (ACC_WIDTH - 1)));

    logic                        clk;
    logic                        reset;
    logic                        sample_tick;
    logic                        arm;
    logic        [KI_WIDTH-1:0]  ki;
    logic signed [IN_WIDTH-1:0]  error;
    logic                        antiwindup_disable;
    logic                        past_limit;
    logic signed [OUT_WIDTH-1:0] i_action;

    int error_count = 0;

    i_controller #(
        .IN_WIDTH   (IN_WIDTH),
        .KI_WIDTH   (KI_WIDTH),
        .SHIFT_BITS (SHIFT_BITS),
        .ACC_WIDTH  (ACC_WIDTH),
        .OUT_WIDTH  (OUT_WIDTH)
    ) DUT (
        .clk                (clk),
        .reset              (reset),
        .sample_tick        (sample_tick),
        .arm                (arm),
        .ki                 (ki),
        .error              (error),
        .antiwindup_disable (antiwindup_disable),
        .past_limit         (past_limit),
        .i_action           (i_action)
    );

    initial begin
        clk = 1'b0;
        forever #5 clk = ~clk;
    end

    function automatic logic signed [OUT_WIDTH-1:0] calc_expected_action(
        input logic signed [ACC_WIDTH-1:0] sum_val,
        input logic        [KI_WIDTH-1:0]  k_val
    );
        localparam int PROD_W = ACC_WIDTH + KI_WIDTH + 1;
        logic signed [PROD_W-1:0] k_ext;
        logic signed [PROD_W-1:0] scaled;
    begin
        k_ext  = PROD_W'({1'b0, k_val});
        scaled = (PROD_W'(sum_val) * k_ext) >>> SHIFT_BITS;
        return OUT_WIDTH'(scaled);
    end
    endfunction

    task automatic pulse_tick;
    begin
        @(negedge clk);
        sample_tick = 1'b1;
        @(posedge clk);
        @(negedge clk);
        sample_tick = 1'b0;
        // Allow one additional posedge so registered i_action reflects the new sum_q
        @(posedge clk);
        #1;
    end
    endtask

    task automatic check(
        input logic signed [ACC_WIDTH-1:0] expected_sum,
        input logic        [KI_WIDTH-1:0]  k_val,
        input string                       todo
    );
        logic signed [OUT_WIDTH-1:0] expected_action;
    begin
        expected_action = calc_expected_action(expected_sum, k_val);

        if (DUT.sum_q !== expected_sum) begin
            error_count++;
            $display("FAIL: %s: sum_q = %0d, expected = %0d", todo, DUT.sum_q, expected_sum);
        end

        if (i_action !== expected_action) begin
            error_count++;
            $display("FAIL: %s: i_action = %0d, expected = %0d", todo, i_action, expected_action);
        end
    end
    endtask

    initial begin
        reset              = 1'b1;
        sample_tick        = 1'b0;
        arm                = 1'b0;
        ki                 = '0;
        error              = '0;
        antiwindup_disable = 1'b0;
        past_limit         = 1'b0;

        // Case 1: Synchronous reset clears accumulator and i_action to 0
        repeat (2) @(posedge clk);
        @(negedge clk);
        reset = 1'b0;
        @(posedge clk);
        #1;
        check('0, 4'd0, "after synchronous reset");

        // Case 2: Non-sample_tick clock cycles do not accumulate error
        @(negedge clk);
        arm   = 1'b1;
        ki    = 4'd4;
        error = 17'sd200;
        repeat (3) @(posedge clk);
        #1;
        check('0, 4'd4, "no accumulation without sample_tick");

        // Case 3: Integral action adds up once per sample_tick and scales by (Ki * sum) >>> 5
        // 4 ticks of error = +200 -> sum = 800, action = (800 * 4) >>> 5 = 100
        repeat (4) pulse_tick();
        check(21'sd800, 4'd4, "4 ticks of +200 error with ki=4");

        // Case 4: Conditional anti-windup freeze (windup enabled: antiwindup_disable=0, past_limit=1)
        @(negedge clk);
        past_limit         = 1'b1;
        antiwindup_disable = 1'b0;
        repeat (3) pulse_tick();
        check(21'sd800, 4'd4, "anti-windup freeze holds sum at 800 when past_limit=1");

        // Case 5: Anti-windup disabled (antiwindup_disable=1) allows sum to keep increasing past limit
        // 2 more ticks of +200 -> sum = 1200, action = (1200 * 4) >>> 5 = 150
        @(negedge clk);
        antiwindup_disable = 1'b1;
        repeat (2) pulse_tick();
        check(21'sd1200, 4'd4, "antiwindup_disable=1 allows sum to continue to 1200");

        // Case 6: Arm switch off (!arm) clears sum to 0
        @(negedge clk);
        arm                = 1'b0;
        past_limit         = 1'b0;
        antiwindup_disable = 1'b0;
        pulse_tick();
        check('0, 4'd4, "arm=0 clears sum to 0");

        // Case 7: Re-arm and accumulate, then set ki=0 to verify zero gain clears sum to 0
        @(negedge clk);
        arm   = 1'b1;
        ki    = 4'd4;
        error = 17'sd300;
        pulse_tick();
        check(21'sd300, 4'd4, "re-armed with ki=4 adds +300");

        @(negedge clk);
        ki = 4'd0;
        pulse_tick();
        check('0, 4'd0, "ki=0 clears sum to 0");

        // Case 8: Positive and negative accumulator saturation clamping (ACC_MAX / ACC_MIN)
        @(negedge clk);
        reset = 1'b1;
        pulse_tick();
        @(negedge clk);
        reset              = 1'b0;
        arm                = 1'b1;
        ki                 = 4'd2;
        antiwindup_disable = 1'b1;
        past_limit         = 1'b0;
        error              = 17'sd65535;
        repeat (25) pulse_tick();
        check(ACC_MAX, 4'd2, "positive saturation clamps at ACC_MAX");

        @(negedge clk);
        reset = 1'b1;
        pulse_tick();
        @(negedge clk);
        reset = 1'b0;
        error = -17'sd65536;
        repeat (25) pulse_tick();
        check(ACC_MIN, 4'd2, "negative saturation clamps at ACC_MIN");

        if (error_count == 0) $display("PASS tb_i_controller");
        else                  $display("FAIL tb_i_controller: %0d errors", error_count);
        $finish;
    end
endmodule