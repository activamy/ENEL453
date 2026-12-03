`timescale 1ns / 1ps
//==============================================================================
// Module: tb_pi_controller
//
// Purpose
//   Self-checking testbench for pi_controller (p_controller + i_controller,
//   one final +/-255 limit, conditional anti-windup). Every check prints
//   [PASS] or [FAIL]; a summary with the totals is printed at the end.
//
// What is tested
//    1  Reset values
//    2  error output is combinational and never wraps (full 17-bit range)
//    3  Ki = 0 behaves exactly like the P controller (incl. limit boundaries)
//    4  P part is registered: only changes on sample_tick
//    5  Integral action grows once per sample; anti-windup freezes it (+)
//    6  Same, in the negative direction
//    7  Anti-windup only freezes in the direction of the error
//    8  Anti-windup OFF (sw[11] up): windup is visible
//    9  Anti-windup OFF, long run: I part must not wrap and flip the command
//   10  Arithmetic shift (>>>) rounds toward minus infinity, not a huge value
//   11  The limit is applied once, to the SUM (P > 255 with negative I)
//   12  Disarm (arm = 0) holds the sum at zero; re-arm restarts from zero
//   13  Ki = 0 clears the sum
//   14  Integrator saturates at its limits instead of wrapping
//   15  Reset in the middle of a run clears everything
//   16  Random scoreboard against a behavioural model (arm/ki/kp/ref/meas)
//
// Notes
//   - Inputs are driven on the falling clock edge, so there are no races with
//     the DUT's rising-edge flops.
//   - sample_tick is generated here as a one-clock pulse; "tick()" also
//     waits two more clocks so that every registered value has settled.
//   - Tests 1-8 and 10-16 use values that stay inside the I-part width, so
//     they check the control law. Test 9 checks the width limit on purpose.
//   - Compile order: disk_pkg, p_controller, i_controller, pi_controller,
//     tb_pi_controller.
//==============================================================================

module tb_pi_controller;
    import disk_pkg::*;

    //--------------------------------------------------------------------------
    // Parameters (must match the instance below)
    //--------------------------------------------------------------------------
    localparam time CLK_PERIOD = 10ns;
    localparam int  SHIFT_BITS = 5;
    localparam int  ACC_WIDTH  = 21;
    localparam int  IN_MAX     = (2 ** (POSITION_WIDTH - 1)) - 1;
    localparam int  CMD_LIMIT  = 255;

    //--------------------------------------------------------------------------
    // DUT signals
    //--------------------------------------------------------------------------
    logic                              clk = 1'b0;
    logic                              reset;
    logic                              sample_tick;
    logic                              arm;
    logic signed [POSITION_WIDTH-1:0]  reference;
    logic signed [POSITION_WIDTH-1:0]  measured;
    logic        [KP_WIDTH-1:0]        kp;
    logic        [KP_WIDTH-1:0]        ki;
    logic                              antiwindup_disable;
    logic signed [POSITION_WIDTH:0]    error;
    logic signed [COMMAND_WIDTH-1:0]   command;

    pi_controller #(
        .IN_WIDTH   (POSITION_WIDTH),
        .KP_WIDTH   (KP_WIDTH),
        .KI_WIDTH   (KP_WIDTH),
        .FRAC_BITS  (0),
        .SHIFT_BITS (SHIFT_BITS),
        .ACC_WIDTH  (ACC_WIDTH),
        .OUT_WIDTH  (COMMAND_WIDTH)
    ) dut (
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

    //--------------------------------------------------------------------------
    // Clock and watchdog
    //--------------------------------------------------------------------------
    always #(CLK_PERIOD / 2) clk = ~clk;

    initial begin
        #20ms;
        $display("[FAIL] WATCHDOG: simulation did not finish");
        $finish;
    end

    //--------------------------------------------------------------------------
    // Pass / fail bookkeeping
    //--------------------------------------------------------------------------
    int pass_count = 0;
    int fail_count = 0;

    task automatic check(input string name, input bit cond);
        if (cond) begin
            pass_count++;
            $display("[PASS] %s", name);
        end else begin
            fail_count++;
            $display("[FAIL] %s  (t = %0t)", name, $time);
        end
    endtask

    task automatic check_eq(input string name, input int got, input int expected);
        if (got == expected) begin
            pass_count++;
            $display("[PASS] %s  (= %0d)", name, got);
        end else begin
            fail_count++;
            $display("[FAIL] %s: got %0d, expected %0d  (t = %0t)",
                     name, got, expected, $time);
        end
    endtask

    //--------------------------------------------------------------------------
    // Helpers
    //--------------------------------------------------------------------------
    // Integrator sum, read from inside i_controller
    function automatic int get_sum();
        return int'(dut.u_i_controller.sum_q);
    endfunction

    // One sample_tick pulse, then two idle clocks so everything settles
    task automatic tick();
        @(negedge clk); sample_tick = 1'b1;
        @(negedge clk); sample_tick = 1'b0;
        repeat (2) @(negedge clk);
    endtask

    // Set all inputs (on a falling edge), then let them settle for a clock
    task automatic drive(input int r_i, input int m_i, input int kp_i,
                         input int ki_i, input bit arm_i, input bit aw_dis_i);
        @(negedge clk);
        reference          = POSITION_WIDTH'(r_i);
        measured           = POSITION_WIDTH'(m_i);
        kp                 = KP_WIDTH'(kp_i);
        ki                 = KP_WIDTH'(ki_i);
        arm                = arm_i;
        antiwindup_disable = aw_dis_i;
        @(negedge clk);
    endtask

    // Synchronous reset for two clocks
    task automatic apply_reset();
        @(negedge clk); reset = 1'b1;
        repeat (2) @(negedge clk);
        reset = 1'b0;
        @(negedge clk);
    endtask

    //--------------------------------------------------------------------------
    // Behavioural model (used by the random test only)
    //--------------------------------------------------------------------------
    int m_sum;
    int m_p;

    task automatic model_reset();
        m_sum = 0;
        m_p   = 0;
    endtask

    // Mirrors what the DUT does on one sample_tick
    task automatic model_tick();
        int err, i_old, total;
        bit past;
        err   = int'(reference) - int'(measured);
        i_old = (m_sum * int'(ki)) >>> SHIFT_BITS;
        total = m_p + i_old;
        past  = ((total >  CMD_LIMIT) && (err > 0)) ||
                ((total < -CMD_LIMIT) && (err < 0));
        if (!arm || (ki == 0))
            m_sum = 0;
        else if (antiwindup_disable || !past)
            m_sum = m_sum + err;
        m_p = err * int'(kp);
    endtask

    function automatic int model_cmd();
        int total;
        total = m_p + ((m_sum * int'(ki)) >>> SHIFT_BITS);
        if (total >  CMD_LIMIT) return  CMD_LIMIT;
        if (total < -CMD_LIMIT) return -CMD_LIMIT;
        return total;
    endfunction

    //--------------------------------------------------------------------------
    // Test sequence
    //--------------------------------------------------------------------------
    bit  ok;
    int  prev_sum;
    int  mismatches;
    int  acc_max;
    int  acc_min;

    initial begin
        // Initial input values
        reset              = 1'b0;
        sample_tick        = 1'b0;
        arm                = 1'b1;
        reference          = '0;
        measured           = '0;
        kp                 = '0;
        ki                 = '0;
        antiwindup_disable = 1'b0;
        acc_max            =  (1 << (ACC_WIDTH - 1)) - 1;
        acc_min            = -(1 << (ACC_WIDTH - 1));

        $display("==============================================================");
        $display(" tb_pi_controller: start");
        $display("==============================================================");

        //----------------------------------------------------------------------
        // TEST 1: reset values
        //----------------------------------------------------------------------
        $display("--- TEST 1: reset values");
        drive(100, 40, 2, 8, 1, 0);          // error present while resetting
        apply_reset();
        check_eq("T1 command is 0 after reset", command, 0);
        check_eq("T1 integrator sum is 0 after reset", get_sum(), 0);

        //----------------------------------------------------------------------
        // TEST 2: error output is combinational, full range
        //----------------------------------------------------------------------
        $display("--- TEST 2: error output");
        drive(100, 40, 0, 0, 1, 0);
        check_eq("T2 error = 100 - 40 (no tick needed)", error, 60);
        drive(0, 40, 0, 0, 1, 0);
        check_eq("T2 error = 0 - 40", error, -40);
        drive(IN_MAX, -IN_MAX - 1, 0, 0, 1, 0);
        check_eq("T2 error at positive extreme (no wrap)", error, 2 * IN_MAX + 1);
        drive(-IN_MAX - 1, IN_MAX, 0, 0, 1, 0);
        check_eq("T2 error at negative extreme (no wrap)", error, -(2 * IN_MAX + 1));

        //----------------------------------------------------------------------
        // TEST 3: Ki = 0 is exactly the P controller
        //----------------------------------------------------------------------
        $display("--- TEST 3: Ki = 0 gives P control only");
        apply_reset();
        drive(100, 40, 2, 0, 1, 0);          // error 60, Kp 2
        check_eq("T3 command still 0 before first tick", command, 0);
        tick();
        check_eq("T3 Kp*error = 120", command, 120);
        ok = 1;
        repeat (10) begin
            tick();
            if (command != 120 || get_sum() != 0) ok = 0;
        end
        check("T3 command stays 120 and sum stays 0 over 10 ticks (Ki = 0)", ok);

        drive(0, 40, 3, 0, 1, 0);            // error -40, Kp 3
        tick();
        check_eq("T3 negative error: -120", command, -120);

        drive(512, 0, 2, 0, 1, 0);           // 1024 -> limit
        tick();
        check_eq("T3 positive limit +255", command, 255);
        drive(-512, 0, 2, 0, 1, 0);
        tick();
        check_eq("T3 negative limit -255", command, -255);

        drive(255, 0, 1, 0, 1, 0);
        tick();
        check_eq("T3 boundary: error 255, Kp 1 -> 255", command, 255);
        drive(256, 0, 1, 0, 1, 0);
        tick();
        check_eq("T3 boundary: error 256, Kp 1 -> 255 (limited)", command, 255);
        drive(-255, 0, 1, 0, 1, 0);
        tick();
        check_eq("T3 boundary: error -255, Kp 1 -> -255", command, -255);
        drive(-256, 0, 1, 0, 1, 0);
        tick();
        check_eq("T3 boundary: error -256, Kp 1 -> -255 (limited)", command, -255);

        drive(IN_MAX, -IN_MAX - 1, 15, 0, 1, 0);
        tick();
        check_eq("T3 largest error x Kp 15 -> +255 (no wrap)", command, 255);
        drive(-IN_MAX - 1, IN_MAX, 15, 0, 1, 0);
        tick();
        check_eq("T3 largest negative error x Kp 15 -> -255 (no wrap)", command, -255);

        //----------------------------------------------------------------------
        // TEST 4: P part changes only on sample_tick
        //----------------------------------------------------------------------
        $display("--- TEST 4: command only updates on sample_tick");
        apply_reset();
        drive(100, 40, 2, 0, 1, 0);
        tick();
        check_eq("T4 command = 120", command, 120);
        drive(200, 40, 2, 0, 1, 0);          // new error, but no tick
        repeat (5) @(negedge clk);
        check_eq("T4 command holds between ticks", command, 120);
        tick();
        check_eq("T4 command updates on the next tick (limited)", command, 255);

        //----------------------------------------------------------------------
        // TEST 5: integral action grows once per sample; anti-windup freezes
        //----------------------------------------------------------------------
        // Kp = 0, Ki = 8, error = 64:  sum = 64n,  I = 64n*8 >>> 5 = 16n
        $display("--- TEST 5: integral action and anti-windup (positive)");
        apply_reset();
        drive(64, 0, 0, 8, 1, 0);
        tick();
        check_eq("T5 after 1 tick: sum = 64", get_sum(), 64);
        check_eq("T5 after 1 tick: command = 16", command, 16);
        ok = 1;
        for (int n = 2; n <= 15; n++) begin
            tick();
            if (command != 16 * n || get_sum() != 64 * n) ok = 0;
        end
        check("T5 command = 16n and sum = 64n for n = 2..15", ok);
        tick();                               // n = 16: I = 256 -> limited
        check_eq("T5 tick 16: command limited to +255", command, 255);
        check_eq("T5 tick 16: sum = 1024", get_sum(), 1024);
        ok = 1;
        repeat (8) begin
            tick();
            if (get_sum() != 1024 || command != 255) ok = 0;
        end
        check("T5 anti-windup: sum frozen at 1024, command stays 255", ok);

        //----------------------------------------------------------------------
        // TEST 6: same, negative direction
        //----------------------------------------------------------------------
        $display("--- TEST 6: integral action and anti-windup (negative)");
        apply_reset();
        drive(-64, 0, 0, 8, 1, 0);
        ok = 1;
        for (int n = 1; n <= 15; n++) begin
            tick();
            if (command != -16 * n || get_sum() != -64 * n) ok = 0;
        end
        check("T6 command = -16n and sum = -64n for n = 1..15", ok);
        tick();
        check_eq("T6 tick 16: command limited to -255", command, -255);
        check_eq("T6 tick 16: sum = -1024", get_sum(), -1024);
        ok = 1;
        repeat (8) begin
            tick();
            if (get_sum() != -1024 || command != -255) ok = 0;
        end
        check("T6 anti-windup: sum frozen at -1024, command stays -255", ok);

        //----------------------------------------------------------------------
        // TEST 7: anti-windup only freezes in the direction of the error
        //----------------------------------------------------------------------
        $display("--- TEST 7: anti-windup checks the error direction");
        apply_reset();
        drive(64, 0, 0, 8, 1, 0);
        repeat (20) tick();                   // saturated and frozen at 1024
        check_eq("T7 saturated: sum = 1024", get_sum(), 1024);
        drive(0, 64, 0, 8, 1, 0);             // error now -64 (opposite sign)
        tick();
        check_eq("T7 opposite error is integrated: sum = 1024 - 64", get_sum(), 960);
        check_eq("T7 command leaves the limit immediately (240)", command, 240);

        //----------------------------------------------------------------------
        // TEST 8: anti-windup disabled -> windup
        //----------------------------------------------------------------------
        $display("--- TEST 8: anti-windup OFF (sw[11] up) shows windup");
        apply_reset();
        drive(64, 0, 0, 8, 1, 1);             // antiwindup_disable = 1
        repeat (40) tick();
        check_eq("T8 sum keeps growing with anti-windup off: 40 * 64", get_sum(), 2560);
        check_eq("T8 command is 255", command, 255);
        drive(0, 64, 0, 8, 1, 1);             // error flips to -64
        repeat (10) tick();
        check_eq("T8 sum has only unwound to 2560 - 640", get_sum(), 1920);
        check_eq("T8 command STILL +255 after error reversed (windup)", command, 255);

        //----------------------------------------------------------------------
        // TEST 9: long windup must not wrap the I part
        //----------------------------------------------------------------------
        // sum = 64 * 80 = 5120, I = 5120 * 8 >>> 5 = 1280. The command must
        // stay at +255. If the I part is truncated to a narrow width it
        // wraps negative and the command flips to -255.
        $display("--- TEST 9: I part width with anti-windup off");
        apply_reset();
        drive(64, 0, 0, 8, 1, 1);
        repeat (80) tick();
        check_eq("T9 sum = 5120", get_sum(), 5120);
        check_eq("T9 command stays +255 (I part did not wrap)", command, 255);

        //----------------------------------------------------------------------
        // TEST 10: arithmetic shift rounds toward minus infinity
        //----------------------------------------------------------------------
        $display("--- TEST 10: arithmetic right shift");
        apply_reset();
        drive(-1, 0, 0, 1, 1, 0);             // error -1, Ki 1: -1 >>> 5 = -1
        tick();
        check_eq("T10 (-1 * 1) >>> 5 = -1", command, -1);
        apply_reset();
        drive(1, 0, 0, 1, 1, 0);              // error +1: 1 >>> 5 = 0
        tick();
        check_eq("T10 ( 1 * 1) >>> 5 = 0", command, 0);

        //----------------------------------------------------------------------
        // TEST 11: the limit is applied once, to P + I
        //----------------------------------------------------------------------
        // Build I = -200 (sum = -800), then P = +400. The total is +200 -> 250
        // after one more integration step. If P were limited to 255 first, the
        // result would be far smaller.
        $display("--- TEST 11: limit applies to the sum, not to P");
        apply_reset();
        drive(-100, 0, 0, 8, 1, 0);
        repeat (8) tick();
        check_eq("T11 sum = -800", get_sum(), -800);
        check_eq("T11 I part alone: command = -200", command, -200);
        drive(200, 0, 2, 8, 1, 0);            // P = 400, error +200
        tick();
        check_eq("T11 sum = -800 + 200", get_sum(), -600);
        check_eq("T11 command = 400 + (-150) = 250 (P not limited first)", command, 250);

        //----------------------------------------------------------------------
        // TEST 12: disarm holds the sum at zero
        //----------------------------------------------------------------------
        $display("--- TEST 12: arm = 0 holds the sum at zero");
        apply_reset();
        drive(64, 0, 0, 8, 1, 0);
        repeat (5) tick();
        check_eq("T12 armed: sum = 320", get_sum(), 320);
        check_eq("T12 armed: command = 80", command, 80);
        drive(64, 0, 0, 8, 0, 0);             // disarm, no tick
        repeat (3) @(negedge clk);
        check_eq("T12 disarmed: sum cleared without waiting for a tick", get_sum(), 0);
        ok = 1;
        repeat (3) begin
            tick();
            if (get_sum() != 0 || command != 0) ok = 0;
        end
        check("T12 disarmed with ticks: sum 0, command 0 (Kp = 0)", ok);
        drive(64, 0, 2, 8, 0, 1);             // disarmed, P only, AW off
        tick();
        check_eq("T12 disarmed: command is P only (2 * 64)", command, 128);
        check_eq("T12 disarmed, AW off: sum still 0", get_sum(), 0);
        drive(64, 0, 0, 8, 1, 0);             // re-arm
        tick();
        check_eq("T12 re-armed: sum restarts from 0 -> 64", get_sum(), 64);
        check_eq("T12 re-armed: command = 16", command, 16);

        //----------------------------------------------------------------------
        // TEST 13: Ki = 0 clears the sum
        //----------------------------------------------------------------------
        $display("--- TEST 13: Ki = 0 clears the sum");
        apply_reset();
        drive(64, 0, 0, 8, 1, 0);
        repeat (5) tick();
        check_eq("T13 sum = 320 before", get_sum(), 320);
        drive(64, 0, 2, 0, 1, 0);             // Ki -> 0
        repeat (3) @(negedge clk);
        check_eq("T13 Ki = 0: sum cleared", get_sum(), 0);
        tick();
        check_eq("T13 Ki = 0: command is P only (128)", command, 128);

        //----------------------------------------------------------------------
        // TEST 14: integrator saturates, never wraps
        //----------------------------------------------------------------------
        $display("--- TEST 14: integrator saturation");
        apply_reset();
        drive(IN_MAX, -IN_MAX - 1, 0, 15, 1, 1);   // error +65535, AW off
        prev_sum = 0;
        ok = 1;
        repeat (30) begin
            tick();
            if (get_sum() < prev_sum || get_sum() < 0) ok = 0;
            prev_sum = get_sum();
        end
        check("T14 sum never decreases or goes negative (positive error)", ok);
        check_eq("T14 sum saturates at the accumulator maximum", get_sum(), acc_max);

        apply_reset();
        drive(-IN_MAX - 1, IN_MAX, 0, 15, 1, 1);   // error -65535, AW off
        prev_sum = 0;
        ok = 1;
        repeat (30) begin
            tick();
            if (get_sum() > prev_sum || get_sum() > 0) ok = 0;
            prev_sum = get_sum();
        end
        check("T14 sum never increases or goes positive (negative error)", ok);
        check_eq("T14 sum saturates at the accumulator minimum", get_sum(), acc_min);

        //----------------------------------------------------------------------
        // TEST 15: reset in the middle of a run
        //----------------------------------------------------------------------
        $display("--- TEST 15: reset during operation");
        apply_reset();
        drive(64, 0, 2, 8, 1, 0);
        repeat (5) tick();
        check("T15 running: command is not 0 before reset", command != 0);
        apply_reset();
        check_eq("T15 sum cleared by reset", get_sum(), 0);
        check_eq("T15 command cleared by reset", command, 0);

        //----------------------------------------------------------------------
        // TEST 16: random scoreboard
        //----------------------------------------------------------------------
        // Ranges are kept small (error <= +/-120, Kp <= 4, anti-windup on) so
        // the I part stays inside its width; the model is the ideal control law.
        $display("--- TEST 16: random scoreboard (3000 samples)");
        apply_reset();
        model_reset();
        mismatches = 0;
        for (int k = 0; k < 3000; k++) begin
            drive(int'($urandom_range(0, 120)) - 60,
                  int'($urandom_range(0, 120)) - 60,
                  int'($urandom_range(0, 4)),
                  int'($urandom_range(0, 15)),
                  ($urandom_range(0, 9) != 0),       // disarmed about 10 %
                  1'b0);
            model_tick();
            tick();
            if (command != model_cmd() || error != (int'(reference) - int'(measured))) begin
                mismatches++;
                if (mismatches <= 5)
                    $display("       mismatch @%0d: ref=%0d meas=%0d kp=%0d ki=%0d arm=%0b  dut=%0d model=%0d",
                             k, reference, measured, kp, ki, arm, command, model_cmd());
            end
        end
        check_eq("T16 random scoreboard mismatches", mismatches, 0);

        //----------------------------------------------------------------------
        // Summary
        //----------------------------------------------------------------------
        $display("==============================================================");
        $display(" tb_pi_controller: %0d passed, %0d failed", pass_count, fail_count);
        if (fail_count == 0)
            $display(" RESULT: ALL TESTS PASSED");
        else
            $display(" RESULT: SOME TESTS FAILED");
        $display("==============================================================");
        $finish;
    end

endmodule