`timescale 1ns / 1ps
//==============================================================================
// Module: position_controller_subsystem
//
// Purpose
//   Deals with the controller modules --> anything that helps measure the
//   position of the disk and calculate the PI gains to affect the controller
//
// Block diagram
//
//   clk, reset --> [downcounter] --(control_tick)--> +
//                                                    |
//   encoder_a,b -> [quad_decoder] --(position)-----> +--> [pi_controller] --> command
//                                                    ^
//   step_up/down -> [setpoint_control] -(setpoint)-> +
//                                                    ^
//   kp, ki, arm, antiwindup_disable -----------------+
//
// Parameters
//   CLK_FREQ  : system clock frequency, Hz   
//   CTRL_FREQ : controller sample rate, Hz   
//
// Inputs
//   clk                : system clock
//   reset              : synchronous active-high reset
//   encoder_a          : synchronized quadrature encoder channel A
//   encoder_b          : synchronized quadrature encoder channel B
//   kp                 : proportional gain value (0 to 15)
//   ki                 : integral gain value (0 to 15)
//   arm                : motor arm status (1 = armed, 0 = hold I sum at 0)
//   antiwindup_disable : 1 disables conditional anti-windup freeze, 0 enables
//   step_up            : debounced step-up button level 
//   step_down          : debounced step-down button level 
//
// Outputs
//   position           : measured shaft position in encoder counts (signed)
//   setpoint           : target shaft position in encoder counts (signed)
//   command            : PI motor command, clamped to +/-COMMAND_MAX 
//
//////////////////////////////////////////////////////////////////////////////////


module position_controller_subsystem
    import disk_pkg::*;                             // shared constants and widths
#(
    parameter int CLK_FREQ    = CLK_FREQ_HZ,        // 100 MHz
    parameter int CTRL_FREQ   = CONTROL_FREQ_HZ     // 100 Hz
 )(
    input  logic                             clk,
    input  logic                             reset,                                      
    input  logic                             encoder_a,
    input  logic                             encoder_b,
    input  logic        [KP_WIDTH-1:0]       kp,
    input  logic        [KP_WIDTH-1:0]       ki,
    input  logic                             arm,
    input  logic                             antiwindup_disable, 
    input  logic                             step_up,
    input  logic                             step_down,
    
    output logic signed [POSITION_WIDTH-1:0] position,
    output logic signed [POSITION_WIDTH-1:0] setpoint,
    output logic signed [COMMAND_WIDTH-1:0]  command
    );
    
    // Clock cycles between controller samples: 100,000,000 / 100 = 1,000,000.
    localparam int CTRL_PERIOD     = CLK_FREQ / CTRL_FREQ;
    
    logic                             control_tick;
    
    //--------------------------------------------------------------------------
    // Clock-enable pulse
    //--------------------------------------------------------------------------
    
    // 100 Hz pulse: tells the controller when to take a sample.
    downcounter #(
        .PERIOD(CTRL_PERIOD)          // 1,000,000 cycles = 10 ms
    ) CONTROL_TICK_GEN (
        .clk(clk),                    // system clock
        .reset(reset),                // synchronous reset
        .enable(1'b1),                // always counting
        .zero(control_tick)           // one-cycle pulse every 10 ms
    );
    
    
    //--------------------------------------------------------------------------
    // The control loop: measure, compare
    //--------------------------------------------------------------------------

    // Measure: encoder channels -> position in counts.
    quad_decoder QUAD_DECODER (
        .clk(clk),                    // system clock
        .reset(reset),                // synchronous reset: position = 0
        .a(encoder_a),                // synchronized channel A
        .b(encoder_b),                // synchronized channel B
        .position(position)           // signed position, counts
    );

    // Setpoint: +/-90 degrees per button press.
    setpoint_control SETPOINT_CONTROL (
        .clk(clk),                    // system clock
        .reset(reset),                // synchronous reset: setpoint = 0
        .step_up(step_up),            // debounced btnR
        .step_down(step_down),        // debounced btnL
        .setpoint(setpoint)           // desired position, counts
    );

    // Compare: command = Kp x (setpoint - position), limited to +/-255.
    // p_controller knows nothing about the disk (it is written to be reused
    // unchanged, for example inside a PI controller), so the disk's sizes and
    // limits are given to it here, as parameters.
    pi_controller #(
        .IN_WIDTH(POSITION_WIDTH),                   // setpoint and position: 16 bits
        .KP_WIDTH(KP_WIDTH),                         // kp: 4 bits, 0 to 15
        .KI_WIDTH(KP_WIDTH),                         // ki: 4 bits, 0 to 15
        .SHIFT_BITS(5),                              // scaling shift for integral
        .FRAC_BITS(0),                               // Kp is a whole number
        .ACC_WIDTH(21),                              // signed accumulator width
        .OUT_WIDTH(COMMAND_WIDTH)                    // command: 9 bits
    ) PI_CONTROLLER (                               
        .clk(clk),                                   // system clock
        .reset(reset),                               // synchronous reset: command = 0
        .sample_tick(control_tick),                  // update 100 times per second
        .arm(arm),                                   // motor armed or not
        .antiwindup_disable(antiwindup_disable),     // windup on or off
        .reference(setpoint),                        // desired position, counts
        .measured(position),                         // measured position, counts
        .kp(kp),                                     // gain from sw[3:0]
        .ki(ki),                                     // gain from sw[7:4]
        .error(),                                    // setpoint - position: not needed here
        .command(command)
    );
endmodule
