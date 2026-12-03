`timescale 1ns / 1ps
//==============================================================================
// Module: i_controller
//
// Purpose
//   Accumulates signed position error once per sample tick, applies unsigned
//   integral gain Ki with a binary right shift (SHIFT_BITS) for scaling, and
//   supports conditional anti-windup freeze as well as reset/disarm/zero-gain
//   clearing.
//
// Block diagram
//
//             arm, ki, antiwindup_disable, past_limit
//                        |   |         |           |
//                        v   v         v           v
//   error (signed) ---> [   i_controller (100 Hz)   ] ---> i_action (signed)
//                                ^
//                                |
//                        clk, reset, sample_tick
//
// Parameters
//   IN_WIDTH   : signed error width in bits (matches position/setpoint width)
//   KI_WIDTH   : unsigned integral gain width in bits (sw[7:4] = 0 to 15)
//   SHIFT_BITS : arithmetic right-shift amount for scaling Ki * sum
//   ACC_WIDTH  : signed accumulator width in bits (21 bits = sign + 20 bits)
//   OUT_WIDTH  : signed integral action output width in bits
//
// Inputs
//   clk                : system clock
//   reset              : synchronous active-high reset
//   sample_tick        : one-cycle sample pulse (100 Hz control_tick)
//   arm                : motor arm status (1 = armed, 0 = hold sum at 0)
//   ki                 : unsigned integral gain from sw[7:4] (0 to 15)
//   error              : signed position error (setpoint - position)
//   antiwindup_disable : 1 disables conditional freeze (sw[11] up), 0 enables
//   past_limit         : 1 when unclamped total is past +/-255 in error dir
//
// Outputs
//   i_action           : signed scaled integral contribution (Ki * sum) >>> N
//==============================================================================

module i_controller
    import disk_pkg::*;
#(
    parameter int IN_WIDTH   = POSITION_WIDTH,                      // 16-bit
    parameter int KI_WIDTH   = KP_WIDTH,                            // 4 bits as well
    parameter int SHIFT_BITS = 5,                                   // chosen by iterations in record
    parameter int ACC_WIDTH  = 21,                                  // chosen to be at least larger than 16 to not max out fast
    parameter int OUT_WIDTH  = COMMAND_WIDTH + 2                
)(
    input  logic                        clk,
    input  logic                        reset,
    input  logic                        sample_tick,
    input  logic                        arm,
    input  logic        [KI_WIDTH-1:0]  ki,
    input  logic signed [IN_WIDTH-1:0]  error,
    input  logic                        antiwindup_disable,
    input  logic                        past_limit,

    output logic signed [OUT_WIDTH-1:0] i_action
);

    localparam logic signed [ACC_WIDTH-1:0] ACC_MAX = ACC_WIDTH'( (1 << (ACC_WIDTH - 1)) - 1 );
    localparam logic signed [ACC_WIDTH-1:0] ACC_MIN = -(ACC_WIDTH'(1 << (ACC_WIDTH - 1)));

    localparam int PROD_WIDTH = ACC_WIDTH + KI_WIDTH + 1;

    logic signed [ACC_WIDTH-1:0]  sum_q;
    logic signed [ACC_WIDTH-1:0]  sum_next;

    logic signed [ACC_WIDTH:0]    sum_plus_err;
    logic signed [PROD_WIDTH-1:0] ki_signed;
    logic signed [PROD_WIDTH-1:0] scaled_product;

    always_comb begin
        sum_plus_err = (ACC_WIDTH + 1)'(sum_q) + (ACC_WIDTH + 1)'(error);           // forced to same width 
        sum_next     = sum_q;                                           

        if (!arm || (ki == '0)) begin                                               // motor disarmed or ki == 0
            sum_next = '0;
        end else if (sample_tick) begin
            if (antiwindup_disable || !past_limit) begin    
                if (sum_plus_err > (ACC_WIDTH + 1)'(ACC_MAX)) begin
                    sum_next = ACC_MAX;
                end else if (sum_plus_err < (ACC_WIDTH + 1)'(ACC_MIN)) begin
                    sum_next = ACC_MIN;
                end else begin
                    sum_next = sum_plus_err[ACC_WIDTH-1:0];
                end
            end
        end
    end

    always_ff @(posedge clk) begin
        if (reset) begin
            sum_q <= '0;
        end else begin
            sum_q <= sum_next;
        end
    end

    always_comb begin
        // Zero-extend unsigned ki into signed product width so multiplication is signed
        ki_signed      = PROD_WIDTH'({1'b0, ki});
        scaled_product = (PROD_WIDTH'(sum_q) * ki_signed) >>> SHIFT_BITS;       // calculated
        i_action       = OUT_WIDTH'(scaled_product);
    end

endmodule