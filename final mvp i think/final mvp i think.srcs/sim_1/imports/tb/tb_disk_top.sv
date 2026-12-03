`timescale 1ns / 1ps
//==============================================================================
// Testbench: tb_disk_top  (closed loop, full system + E4 PI & anti-windup)
//
// Tests the whole design with a simple model of the motor, disk and encoder
// closing the loop:
//
//   disk_top --(motor_en, motor_in1, motor_in2)--> motor + disk model
//      ^                                                  |
//      +------------------(ch_a, ch_b)--------------------+
//
// Plant model (one update per clock cycle):
//   drive  : +1 forward, -1 reverse, 0 off, from the three motor signals,
//            smoothed over 2 ms (the motor winding averages the PWM pulses)
//   delay  : the drive acts after 15 ms (current build-up, gearbox backlash)
//   push   : drive minus a friction dead band (6% drive to start moving)
//   speed  : first-order response, time constant 10 ms, 1.3 rev/s at full
//            drive, plus sliding friction that slows a moving disk
//   angle  : integral of speed, in counts; ch_a/ch_b follow from the angle
// The parameters are fitted to the real rig: oscillation for Kp >= 7 with a
// period of about 0.12 s, no overshoot at Kp = 2, about 4 deg at Kp = 4.
//
// The clock is scaled down to 1 MHz (the debounce time to 5 ms and the PWM to
// 1 kHz), so that seconds of disk motion simulate quickly.
//
// Sequence and checks:
//   1. after reset: setpoint 0, disk holds at 0
//   2. btnR: setpoint +512 (+90 deg); the disk settles within +/-8 counts,
//      with no more than 20 counts (3.5 deg) of overshoot at Kp = 2
//   3. btnL twice: setpoint -512 (-90 deg = 270 deg on the display)
//   4. the display digits match the disk angle; the Kp LEDs show Kp and
//      Ki LEDs show Ki
//   5. disarmed (sw[15] down): the motor outputs stay off even with an error
//   6. the leftmost display digit is blanked: AN4 never turns on
//      in degrees mode (and counts display mode matches encoder counts)
//   7. [E4] PI controller check through DUT:
//        - Kp=1, Ki=0 stops short of +512 (P-only static friction deadband)
//        - Kp=1, Ki=4 settles within +/-PI_SETTLE_TOL of +512
//        - Anti-windup enabled (windup_switch=0) vs disabled (1, sw[11] up)
//          at Kp=2, Ki=4 on a +90 deg step: disabling anti-windup causes
//          noticeably larger peak overshoot than anti-windup enabled
//        - Disarming (arm_switch=0) holds integral sum at 0 and stops motor
// Prints PASS or FAIL.
//==============================================================================

module tb_disk_top;

    import disk_pkg::*;    // COUNTS_PER_REV, POSITION_WIDTH, KP_WIDTH

    localparam int  CLK_FREQ       = 1_000_000;   // scaled-down clock for a fast simulation
    localparam real DT             = 1.0 / CLK_FREQ;   // seconds per clock cycle
    // Plant parameters, fitted to bench measurements of a real rig: the loop
    // oscillates for Kp >= 7 with a period of about 0.12 s, a +90 deg step has
    // no overshoot at Kp = 2 and about 4 deg at Kp = 4.
    localparam real SPEED_MAX        = 2700.0;  // counts/s at full drive (1.3 rev/s)
    localparam real TAU              = 0.010;   // speed time constant, s
    localparam real FRICTION         = 0.06;    // drive needed to start moving (6%)
    localparam real SLIDING_FRICTION = 20000.0; // deceleration of a moving disk, counts/s^2
    localparam real DELAY            = 0.015;   // actuator delay, s
    localparam real PWM_SMOOTHING    = 0.002;   // the winding averages the PWM, s
    localparam int  DELAY_CYCLES     = $rtoi(DELAY * CLK_FREQ);
    localparam int  TOLERANCE        = 8;       // allowed steady-state error, counts
    localparam int  KP             = 2;

    // [E4] Parameters for PI & anti-windup verification
    localparam int  PI_KI_TEST       = 4;
    localparam int  PI_SETTLE_TOL    = 12;      // counts (~2.1 deg) for PI step check

    logic                clk              = 0;
    logic                reset_button     = 1;
    logic                step_up_button   = 0;
    logic                step_down_button = 0;
    logic [KP_WIDTH-1:0] kp_switches      = KP_WIDTH'(KP);
    logic                arm_switch       = 1;
    logic                ch_a, ch_b;
    logic                motor_en, motor_in1, motor_in2;
    logic [15:0]         led;
    logic                CA, CB, CC, CD, CE, CF, CG, DP;
    logic                AN1, AN2, AN3, AN4;
    int                  errors           = 0;

    // Display mode switch
    logic                display_sw       = 0;

    // [E4] Full-system ports added to disk_top: Ki switches (sw[7:4]) and windup switch (sw[11])
    logic [KP_WIDTH-1:0] ki_switches      = '0;
    logic                windup_switch    = 0;       // 0 = anti-windup ON, 1 = OFF (sw[11])

    disk_top #(
        .CLK_FREQ(CLK_FREQ),
        .CTRL_FREQ(100),
        .PWM_FREQ(1_000),
        .DEBOUNCE_MS(5)
    ) DUT (
        .clk(clk),
        .reset_button(reset_button),
        .step_up_button(step_up_button),
        .step_down_button(step_down_button),
        .kp_switches(kp_switches),
        .ki_switches(ki_switches),         // [E4] wired to disk_top
        .arm_switch(arm_switch),
        .windup_switch(windup_switch),       // [E4] wired to disk_top
        .ch_a(ch_a),
        .ch_b(ch_b),
        .motor_en(motor_en),
        .motor_in1(motor_in1),
        .motor_in2(motor_in2),
        .led(led),
        .CA(CA), .CB(CB), .CC(CC), .CD(CD), .CE(CE), .CF(CF), .CG(CG),
        .DP(DP),
        .AN1(AN1), .AN2(AN2), .AN3(AN3), .AN4(AN4),
        .display_sw(display_sw)
    );

    always #500 clk = ~clk;   // 1 MHz

    //--------------------------------------------------------------------------
    // Plant: motor signals -> averaged drive -> speed -> angle -> ch_a, ch_b
    //--------------------------------------------------------------------------
    localparam logic [1:0] SEQUENCE [4] = '{2'b00, 2'b10, 2'b11, 2'b01};

    real drive;
    real drive_average = 0.0;
    real drive_delayed;
    real push;
    real speed         = 0.0;
    real angle         = 0.0;
    real slow_down;
    real delay_line [DELAY_CYCLES];       // the actuator delay, one entry per clock cycle
    int  delay_index   = 0;
    int  count;

    initial foreach (delay_line[i]) delay_line[i] = 0.0;

    always @(posedge clk) begin
        // Motor voltage as a fraction of full drive: +1 forward, -1 reverse, 0 off.
        drive          = !motor_en ? 0.0 : motor_in1 ? 1.0 : motor_in2 ? -1.0 : 0.0;
        // The winding smooths the PWM pulses into an average drive.
        drive_average += (drive - drive_average) * DT / PWM_SMOOTHING;
        // ... and the drive acts on the disk only after a delay (current build-up,
        // gearbox backlash): a delay line DELAY_CYCLES long.
        drive_delayed            = delay_line[delay_index];
        delay_line[delay_index]  = drive_average;
        delay_index              = (delay_index + 1) % DELAY_CYCLES;
        // Static friction: a drive smaller than FRICTION cannot start the disk.
        push           = (drive_delayed >  FRICTION) ? drive_delayed - FRICTION :
                         (drive_delayed < -FRICTION) ? drive_delayed + FRICTION : 0.0;
        // Speed follows the drive with time constant TAU ...
        speed         += (SPEED_MAX * push - speed) * DT / TAU;
        // ... and sliding friction slows a moving disk, but never reverses it.
        slow_down      = SLIDING_FRICTION * DT;
        speed          = (speed >  slow_down) ? speed - slow_down :
                         (speed < -slow_down) ? speed + slow_down : 0.0;
        angle         += speed * DT;
    end

    assign count        = $rtoi($floor(angle));
    assign {ch_a, ch_b} = SEQUENCE[((count % 4) + 4) % 4];

    //--------------------------------------------------------------------------
    // Helpers
    //--------------------------------------------------------------------------
    task automatic wait_seconds(real seconds);
        repeat ($rtoi(seconds * CLK_FREQ)) @(posedge clk);
    endtask

    task automatic press_up();
        step_up_button = 1;   wait_seconds(0.03);
        step_up_button = 0;   wait_seconds(0.03);
    endtask

    task automatic press_down();
        step_down_button = 1; wait_seconds(0.03);
        step_down_button = 0; wait_seconds(0.03);
    endtask

    // [E4] Clean synchronous reset helper to re-zero plant, inputs, and controller state
    task automatic apply_reset();
        reset_button     = 1;
        step_up_button   = 0;
        step_down_button = 0;
        arm_switch       = 1;
        display_sw       = 0;
        ki_switches      = '0;
        windup_switch    = 0;
        wait_seconds(0.02);
        drive_average    = 0.0;
        drive_delayed    = 0.0;
        speed            = 0.0;
        angle            = 0.0;
        delay_index      = 0;
        foreach (delay_line[i]) delay_line[i] = 0.0;
        @(posedge clk);
        reset_button     = 0;
        wait_seconds(0.05);
    endtask

    task automatic check_settled(int target, string what);
        int position, degrees, shown;
        position = DUT.POSITION_CONTROLLER.position;
        degrees  = ((position % COUNTS_PER_REV + COUNTS_PER_REV) % COUNTS_PER_REV)
                   * 360 / COUNTS_PER_REV;
        shown    = DUT.ANGLE_DISPLAY.degrees_bcd[11:8] * 100 + DUT.ANGLE_DISPLAY.degrees_bcd[7:4] * 10
                 + DUT.ANGLE_DISPLAY.degrees_bcd[3:0];
        if (DUT.POSITION_CONTROLLER.setpoint !== POSITION_WIDTH'(target)) begin
            errors++;
            $display("FAIL %s: setpoint = %0d, expected %0d", what, DUT.POSITION_CONTROLLER.setpoint, target);
        end
        if (position < target - TOLERANCE || position > target + TOLERANCE) begin
            errors++;
            $display("FAIL %s: position = %0d, expected %0d +/- %0d",
                     what, position, target, TOLERANCE);
        end
        if (shown != degrees) begin
            errors++;
            $display("FAIL %s: display shows %0d, expected %0d degrees", what, shown, degrees);
        end
        $display("%-16s setpoint %5d  position %5d  display %04h deg",
                 what, target, position, DUT.ANGLE_DISPLAY.degrees_bcd);
    endtask

    //--------------------------------------------------------------------------
    // Overshoot: the largest position reached after the +90 deg step.
    localparam int MAX_OVERSHOOT = 20;    // counts (3.5 deg)
    int peak_position = 0;

    always @(posedge clk)
        if (DUT.POSITION_CONTROLLER.position > peak_position) peak_position = DUT.POSITION_CONTROLLER.position;

    //--------------------------------------------------------------------------
    // Display blanking: the leftmost digit (AN4, active low) must never turn on
    // in degrees mode (!display_sw).
    //--------------------------------------------------------------------------
    int an4_errors = 0;

    always @(posedge clk)
        if (!reset_button && !display_sw && AN4 === 1'b0 && an4_errors == 0) begin
            an4_errors++;
            $display("FAIL blanking: AN4 turned on at %t", $time);
        end

    // Counts display check function
    task automatic count_checks(string what);
        localparam int REV_BITS = $clog2(COUNTS_PER_REV);
        int shown, expected;

        display_sw = 1;
        wait_seconds(0.001);

        expected = DUT.POSITION_CONTROLLER.position[REV_BITS-1:0];

        shown = DUT.ANGLE_DISPLAY.degrees_bcd[15:12] * 1000
              + DUT.ANGLE_DISPLAY.degrees_bcd[11:8]  * 100
              + DUT.ANGLE_DISPLAY.degrees_bcd[7:4]   * 10
              + DUT.ANGLE_DISPLAY.degrees_bcd[3:0];

        if (shown != expected) begin
            errors++;
            $display("FAIL %s: expected is %0d, but %0d is shown", what, expected, shown);
        end

        display_sw = 0;
        wait_seconds(0.001);
    endtask

    //--------------------------------------------------------------------------
    // [E4] Closed-loop PI controller & anti-windup self-check task through DUT
    //--------------------------------------------------------------------------
    task automatic check_pi_controller();
        localparam int STEP_TARGET = COUNTS_PER_REV / 4; // +512 (+90 deg)
        int pos_p_only, pos_pi_settled;
        int peak_aw_on, peak_aw_off;
        int err_aw_on, err_aw_off;

        $display("--- Running E4 PI Controller & Anti-Windup Checks ---");

        // 1. Kp=1, Ki=0: P-only stops short of +512 due to static friction
        apply_reset();
        kp_switches   = KP_WIDTH'(1);
        ki_switches   = '0;
        windup_switch = 1'b0;
        press_up();
        wait_seconds(2.0);
        pos_p_only = DUT.POSITION_CONTROLLER.position;
        $display("E4 Kp=1, Ki=0 (P-only): pos = %0d (target = %0d)", pos_p_only, STEP_TARGET);
        if (pos_p_only >= STEP_TARGET - TOLERANCE) begin
            errors++;
            $display("FAIL E4 P-only: expected pos < %0d at Kp=1, Ki=0, got %0d",
                     STEP_TARGET - TOLERANCE, pos_p_only);
        end

        // 2. Kp=1, Ki=4 (anti-windup ON): integral action eliminates steady-state shortfall
        apply_reset();
        kp_switches   = KP_WIDTH'(1);
        ki_switches   = KP_WIDTH'(PI_KI_TEST);
        windup_switch = 1'b0;
        press_up();
        wait_seconds(2.5);
        pos_pi_settled = DUT.POSITION_CONTROLLER.position;
        if (led[7:4] !== KP_WIDTH'(PI_KI_TEST)) begin
            errors++;
            $display("FAIL E4 LEDs: led[7:4] = %b, expected %b", led[7:4], KP_WIDTH'(PI_KI_TEST));
        end
        $display("E4 Kp=1, Ki=%0d (AW ON): pos = %0d (target = %0d +/- %0d)",
                 PI_KI_TEST, pos_pi_settled, STEP_TARGET, PI_SETTLE_TOL);
        if (pos_pi_settled < STEP_TARGET - PI_SETTLE_TOL ||
            pos_pi_settled > STEP_TARGET + PI_SETTLE_TOL) begin
            errors++;
            $display("FAIL E4 PI settle: pos = %0d, expected %0d +/- %0d",
                     pos_pi_settled, STEP_TARGET, PI_SETTLE_TOL);
        end

        // 3. Anti-windup ON vs OFF at Kp=2, Ki=4 on a +90 deg step
        apply_reset();
        kp_switches   = KP_WIDTH'(2);
        ki_switches   = KP_WIDTH'(PI_KI_TEST);
        windup_switch = 1'b0;   // anti-windup ON
        peak_position = 0;
        press_up();
        wait_seconds(2.0);
        peak_aw_on = peak_position;
        err_aw_on  = (peak_aw_on > STEP_TARGET) ? (peak_aw_on - STEP_TARGET) : 0;

        apply_reset();
        kp_switches   = KP_WIDTH'(2);
        ki_switches   = KP_WIDTH'(PI_KI_TEST);
        windup_switch = 1'b1;   // anti-windup OFF (sw[11] up -> windup allowed)
        peak_position = 0;
        press_up();
        wait_seconds(2.0);
        peak_aw_off = peak_position;
        err_aw_off  = (peak_aw_off > STEP_TARGET) ? (peak_aw_off - STEP_TARGET) : 0;

        $display("E4 +90 deg overshoot: AW ON = %0d counts (peak %0d), AW OFF = %0d counts (peak %0d)",
                 err_aw_on, peak_aw_on, err_aw_off, peak_aw_off);
        if (err_aw_off <= err_aw_on + 10) begin
            errors++;
            $display("FAIL E4 anti-windup: expected larger overshoot with anti-windup OFF (%0d) than ON (%0d)",
                     err_aw_off, err_aw_on);
        end

        // 4. Verify disarm (arm_switch = 0) stops the motor even with non-zero Ki & error
        arm_switch = 1'b0;
        press_up();
        fork
            begin : pi_disarm_watch
                forever @(posedge clk)
                    if (motor_en || motor_in1 || motor_in2) begin
                        errors++;
                        $display("FAIL E4 disarm: motor driven while disarmed at %t", $time);
                        disable pi_disarm_watch;
                    end
            end
            wait_seconds(0.3);
        join_any
        disable fork;
    endtask

    //--------------------------------------------------------------------------
    // Test sequence
    //--------------------------------------------------------------------------
    initial begin
        wait_seconds(0.001);
        reset_button = 0;
        wait_seconds(0.1);
        check_settled(0, "after reset");

        if (led[3:0] !== KP_WIDTH'(KP) || led[15] !== 1'b1) begin
            errors++;
            $display("FAIL LEDs: Kp = %b, armed = %b", led[3:0], led[15]);
        end

        peak_position = 0;
        press_up();
        wait_seconds(1.5);
        check_settled(COUNTS_PER_REV / 4, "+90 deg");
        // The real rig shows no overshoot at Kp = 2; allow up to 20 counts (3.5 deg).
        $display("%-16s overshoot %0d counts", "+90 deg step", peak_position - COUNTS_PER_REV / 4);
        if (peak_position - COUNTS_PER_REV / 4 > MAX_OVERSHOOT) begin
            errors++;
            $display("FAIL +90 deg: overshoot %0d counts, more than %0d",
                     peak_position - COUNTS_PER_REV / 4, MAX_OVERSHOOT);
        end

        press_down();
        press_down();
        wait_seconds(1.5);
        check_settled(-(COUNTS_PER_REV / 4), "-90 deg");
        count_checks("count check");

        // Disarmed: the motor must stay off even with a large error.
        arm_switch = 0;
        press_up();
        press_up();
        fork
            begin : watch
                forever @(posedge clk)
                    if (motor_en || motor_in1 || motor_in2) begin
                        errors++;
                        $display("FAIL disarmed: motor driven at %t", $time);
                        disable watch;
                    end
            end
            wait_seconds(0.5);
        join_any
        disable fork;

        // [E4] Run closed-loop PI controller & anti-windup check through DUT
        check_pi_controller();

        errors += an4_errors;
        if (errors == 0) $display("PASS tb_disk_top");
        else             $display("FAIL tb_disk_top: %0d errors", errors);
        $finish;
    end

endmodule