`timescale 1ns / 1ps
//==============================================================================
// Module: pi_controller
//
// Purpose
//   Combines proportional control (p_controller) and integral control
//   (i_controller) on a shared sample tick, sums their contributions before
//   applying a single +/-255 saturation clamp, and drives conditional
//   anti-windup back to the integrator when the unclamped sum exceeds +/-255
//   in the direction of the current error.
//
// Block diagram
//
//   reference, measured, kp, ki, arm, antiwindup_disable
//        |          |      |   |    |          |
//        +----------+------+---+----+----------+
//                          |
//                          v
//                  [ pi_controller ] ---> command (clamped +/-255)
//                   /             \
//                  v               v
//        [ p_controller ]   [ i_controller ]
//
// Parameters
//   IN_WIDTH   : signed position/setpoint/error width in bits
//   KP_WIDTH   : unsigned proportional gain width in bits (sw[3:0])
//   KI_WIDTH   : unsigned integral gain width in bits (sw[7:4])
//   SHIFT_BITS : arithmetic right-shift amount passed to i_controller
//   ACC_WIDTH  : signed accumulator width passed to i_controller
//   OUT_WIDTH  : signed clamped command output width in bits
//
// Inputs
//   clk                : system clock
//   reset              : synchronous active-high reset
//   sample_tick        : one-cycle sample pulse (100 Hz control_tick)
//   arm                : motor arm status (1 = armed, 0 = hold I sum at 0)
//   reference          : signed target setpoint
//   measured           : signed measured position
//   kp                 : unsigned proportional gain from sw[3:0]
//   ki                 : unsigned integral gain from sw[7:4]
//   antiwindup_disable : 1 disables conditional freeze (sw[11] up), 0 enables
//
// Outputs
//   error              : signed position error (reference - measured)
//   command            : signed motor command clamped to [CMD_MIN, CMD_MAX]
//==============================================================================

module pi_controller
    import disk_pkg::*;
#(
    parameter int IN_WIDTH   = POSITION_WIDTH,
    parameter int KP_WIDTH   = disk_pkg::KP_WIDTH,
    parameter int KI_WIDTH   = disk_pkg::KP_WIDTH,
    parameter int FRAC_BITS  = 0,
    parameter int SHIFT_BITS = 5,
    parameter int ACC_WIDTH  = 21,
    parameter int OUT_WIDTH  = COMMAND_WIDTH
)(
    input  logic                        clk,
    input  logic                        reset,
    input  logic                        sample_tick,
    input  logic                        arm,
    input  logic signed [IN_WIDTH-1:0]  reference,
    input  logic signed [IN_WIDTH-1:0]  measured,
    input  logic        [KP_WIDTH-1:0]  kp,
    input  logic        [KI_WIDTH-1:0]  ki,
    input  logic                        antiwindup_disable,

    output logic signed [IN_WIDTH:0]  error,
    output logic signed [OUT_WIDTH-1:0] command
);
    localparam int P_OUT_WIDTH = IN_WIDTH + KP_WIDTH + 2;
    localparam int I_OUT_WIDTH = ACC_WIDTH;
    localparam int SUM_WIDTH   = ((P_OUT_WIDTH > I_OUT_WIDTH) ? P_OUT_WIDTH : I_OUT_WIDTH) + 2;

    localparam int signed CMD_MAX_VAL = 255;
    localparam int signed CMD_MIN_VAL = -255;
    localparam logic signed [OUT_WIDTH-1:0] CMD_MAX = OUT_WIDTH'(CMD_MAX_VAL);
    localparam logic signed [OUT_WIDTH-1:0] CMD_MIN = OUT_WIDTH'(CMD_MIN_VAL);

    logic signed [P_OUT_WIDTH-1:0]   p_action;
    logic signed [I_OUT_WIDTH-1:0] i_action;
    logic signed [SUM_WIDTH-1:0]   unclamped_sum;
    logic                          past_limit;

    // Instantiate P controller with wide/unlimiting bounds so clamping happens once
    // on (P + I) inside pi_controller. Adjust parameter names if your p_controller
    // uses different parameter identifiers.
    p_controller #(
        .IN_WIDTH  (IN_WIDTH),
        .KP_WIDTH  (KP_WIDTH),
        .FRAC_BITS (FRAC_BITS),
        .OUT_WIDTH (P_OUT_WIDTH)
    ) u_p_controller (
        .clk         (clk),
        .reset       (reset),
        .sample_tick (sample_tick),
       .reference   (reference),
        .measured    (measured),
        .kp          (kp),
        .error       (error),
        .p_action    (p_action)
    );

    i_controller #(
        .IN_WIDTH   (IN_WIDTH + 1),
        .KI_WIDTH   (KI_WIDTH),
        .SHIFT_BITS (SHIFT_BITS),
        .ACC_WIDTH  (ACC_WIDTH),
        .OUT_WIDTH  (I_OUT_WIDTH)
    ) u_i_controller (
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

    always_comb begin
        unclamped_sum = SUM_WIDTH'(p_action) + SUM_WIDTH'(i_action);

        // Freeze integration when unclamped P+I is past +/-255 in the same
        // direction as error
        past_limit = ((unclamped_sum > SUM_WIDTH'(CMD_MAX_VAL)) && ($signed(error) > 0)) ||
                     ((unclamped_sum < SUM_WIDTH'(CMD_MIN_VAL)) && ($signed(error) < 0));

        if (unclamped_sum > SUM_WIDTH'(CMD_MAX_VAL)) begin
            command = CMD_MAX;
        end else if (unclamped_sum < SUM_WIDTH'(CMD_MIN_VAL)) begin
            command = CMD_MIN;
        end else begin
            command = OUT_WIDTH'(unclamped_sum);
        end
    end

endmodule