`timescale 1ns / 1ps
//==============================================================================
// Testbench: tb_pi_controller
//
// Checks the PI controller of enhancement E4, with the disk's parameters
// (16-bit inputs, Kp and Ki 0 to 15, 21-bit integrator, SHIFT_BITS = 5,
// command limited to -255 ... +255):
//   1. Ki = 0 is the P controller: same commands as p_controller, limits
//      included, and the integrator sum stays at zero across samples.
//   2. Integral action alone (Kp = 0): builds up sample by sample.
//   3. Clamping is applied once to the sum of P and I, not to P alone.
//   4. Conditional anti-windup: freezes when past +/-255 in the same direction
//      as error; unwinds when error has the opposite sign.
//   5. Anti-windup disabled (antiwindup_disable = 1): sum winds up past limit.
//   6. Disarmed (arm = 0): sum is held at 0, and restarts from 0 when armed.
//   7. Synchronous reset clears command and integrator sum.
//==============================================================================

module tb_pi_controller;
    import disk_pkg::*;

    localparam int IN_WIDTH   = POSITION_WIDTH;
    localparam int KP_WIDTH   = disk_pkg::KP_WIDTH;
    localparam int KI_WIDTH   = disk_pkg::KP_WIDTH;
    localparam int FRAC_BITS  = 0;
    localparam int SHIFT_BITS = 5;
    localparam int ACC_WIDTH  = 21;
    localparam int OUT_WIDTH  = COMMAND_WIDTH;

    logic                        clk                = 1'b0;
    logic                        reset              = 1'b1;
    logic                        sample_tick        = 1'b0;
    logic                        arm                = 1'b1;
    logic signed [IN_WIDTH-1:0]  reference          = '0;
    logic signed [IN_WIDTH-1:0]  measured           = '0;
    logic        [KP_WIDTH-1:0]  kp                 = '0;
    logic        [KI_WIDTH-1:0]  ki                 = '0;
    logic                        antiwindup_disable = 1'b0;
    logic signed [IN_WIDTH:0]    error;
    logic signed [OUT_WIDTH-1:0] command;

    int checks = 0;
    int errors = 0;

    pi_controller #(
        .IN_WIDTH   (IN_WIDTH),
        .KP_WIDTH   (KP_WIDTH),
        .KI_WIDTH   (KI_WIDTH),
        .FRAC_BITS  (FRAC_BITS),
        .SHIFT_BITS (SHIFT_BITS),
        .ACC_WIDTH  (ACC_WIDTH),
        .OUT_WIDTH  (OUT_WIDTH)
    ) DUT (
        .clk                (clk),
        .reset              (reset),
        .sample_tick        (sample_tick),
        .arm                (arm),
        .reference          (reference),
        .measured           (measured),
        .kp                 (kp),
        .ki                 (ki),
        .antiwindup_disable (antiwindup_disable),
        .error              (error),
        .command            (command)
    );

    always #5 clk = ~clk; // 100 MHz

    task automatic expect_value(int actual, int expected, string what);
        checks++;
        if (actual !== expected) begin
            errors++;
            $display("FAIL %s: got %0d, expected %0d", what, actual, expected);
        end
    endtask

    // Drive inputs, pulse sample_tick for 1 cycle, and wait extra clocks so
    // sum_q -> i_action -> unclamped_sum -> command all settle.
    task automatic sample(
        int ref_value,
        int meas_value,
        int kp_value,
        int ki_value,
        int n = 1
    );
        repeat (n) begin
            @(negedge clk);
            reference   = IN_WIDTH'(ref_value);
            measured    = IN_WIDTH'(meas_value);
            kp          = KP_WIDTH'(kp_value);
            ki          = KI_WIDTH'(ki_value);
            sample_tick = 1'b1;
            @(negedge clk);
            sample_tick = 1'b0;
            repeat (4) @(negedge clk);
        end
    endtask

    task automatic check_p(
        int ref_value,
        int meas_value,
        int kp_value,
        int expected,
        string what
    );
        sample(ref_value, meas_value, kp_value, 0);
        expect_value(command, expected, {"Ki = 0, ", what});
    endtask

    // Clear integrator sum via disarm + tick, then re-arm with zeroed inputs.
    task automatic start_again();
        arm = 1'b0;
        sample(0, 0, 0, 0);
        arm = 1'b1;
    endtask

    initial begin
        repeat (2) @(negedge clk);
        reset = 1'b0;
        @(negedge clk);

        // 1. Ki = 0: P controller behavior and clamping boundaries
        check_p(   100,      0,  1,  100, "Kp 1, positive error");
        check_p(     0,    100,  1, -100, "Kp 1, negative error");
        check_p(    10,      0,  2,   20, "Kp 2");
        check_p(     0,     40,  3, -120, "Kp 3, reverse");
        check_p(   100,     97,  2,    6, "small error");
        check_p(   100,      0,  3,  255, "limited at +255");
        check_p(  -100,      0,  3, -255, "limited at -255");
        check_p( 32767, -32768, 15,  255, "largest positive error");
        check_p(-32768,  32767, 15, -255, "largest negative error");
        check_p(   500,    500, 15,    0, "zero error");
        check_p(   500,      0,  0,    0, "zero gain");

        sample(100, 97, 2, 0, 10);
        expect_value(DUT.u_i_controller.sum_q, 0, "Ki = 0: sum stays 0 over 10 samples");
        expect_value(command, 6, "Ki = 0: still plain P over 10 samples");
        expect_value(error, 3, "error output = reference - measured");

        // 2. Integral action alone (Kp = 0, Ki = 4)
        start_again();
        sample(10, 0, 0, 4);
        expect_value(DUT.u_i_controller.sum_q, 10, "Ki = 4: one sample adds error");
        expect_value(command, 1, "(4 x 10) >>> 5 = 1");
        sample(10, 0, 0, 4, 7);
        expect_value(DUT.u_i_controller.sum_q, 80, "eight samples of +10");
        expect_value(command, 10, "(4 x 80) >>> 5 = 10");

        // 3. Single limit on P + I sum (sum = -800 -> -700, I = -88, P = +300 -> +212)
        start_again();
        sample(0, 800, 0, 4);
        expect_value(DUT.u_i_controller.sum_q, -800, "sum built to -800");
        sample(100, 0, 3, 4);
        expect_value(DUT.p_action, 300, "P part = 3 x 100 = 300 (unlimited)");
        expect_value(DUT.i_action, -88, "I part = (4 x -700) >>> 5 = -88");
        expect_value(command, 212, "single clamp on P+I: 300 - 88 = 212");

        // 4a. Anti-windup at +255
        start_again();
        sample(512, 0, 2, 4);
        expect_value(DUT.u_i_controller.sum_q, 512, "first sample adds (prior total was 0)");
        expect_value(command, 255, "command limited to +255");
        sample(512, 0, 2, 4, 5);
        expect_value(DUT.u_i_controller.sum_q, 512, "anti-windup freezes sum at +255 with err > 0");
        expect_value(DUT.unclamped_sum > 255, 1, "unclamped sum is past +255");
        sample(-20, 0, 2, 4);
        expect_value(DUT.u_i_controller.sum_q, 492, "negative error unwinds sum from 512 to 492");

        // 4b. Anti-windup at -255
        start_again();
        sample(-512, 0, 2, 4);
        sample(-512, 0, 2, 4, 5);
        expect_value(DUT.u_i_controller.sum_q, -512, "anti-windup freezes sum at -512 with err < 0");
        expect_value(command, -255, "command limited to -255");
        sample(20, 0, 2, 4);
        expect_value(DUT.u_i_controller.sum_q, -492, "positive error unwinds sum from -512 to -492");

        // 5. Anti-windup disabled (antiwindup_disable = 1)
        antiwindup_disable = 1'b1;
        start_again();
        sample(512, 0, 2, 4, 6);
        expect_value(DUT.u_i_controller.sum_q, 6 * 512, "antiwindup_disable=1 allows windup");
        expect_value(command, 255, "antiwindup_disable=1 still clamps command to +255");
        antiwindup_enable_reset: antiwindup_disable = 1'b0;

        // 6. Disarmed (arm = 0) holds sum at 0 and restarts cleanly
        arm = 1'b0;
        sample(512, 0, 2, 4, 3);
        expect_value(DUT.u_i_controller.sum_q, 0, "arm=0 holds sum at 0");
        sample(0, 0, 0, 4);
        arm = 1'b1;
        sample(30, 0, 0, 4);
        expect_value(DUT.u_i_controller.sum_q, 30, "re-armed starts from 0");

        // 7. Reset clears command and sum
        @(negedge clk) reset = 1'b1;
        @(negedge clk) reset = 1'b0;
        @(negedge clk);
        expect_value(command, 0, "reset clears command");
        expect_value(DUT.u_i_controller.sum_q, 0, "reset clears sum");

        if (errors == 0) $display("PASS tb_pi_controller (%0d checks)", checks);
        else             $display("FAIL tb_pi_controller: %0d of %0d checks failed", errors, checks);
        $finish;
    end

endmodule