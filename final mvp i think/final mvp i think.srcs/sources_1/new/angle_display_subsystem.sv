`timescale 1ns / 1ps
//==============================================================================
// Module: angle_display_subsystem
//
// Purpose
//   Converts signed shaft encoder counts into an angle within one revolution (0 to 359 degrees), 
//   selects between angle and count display values based on sw10 (display_sw) formats blanking bits, 
//   and turns the selected value to BCD digits for the display.
//
// Block diagram
//
//   position ------------------- + --> [position_to_degrees] -(degrees)-> +
//                               |                                         v
//   display (sw10) ------------> + --> [count_display] -(bcd_val)-----> [bin_to_bcd] --> degrees_bcd
//                                                    -(blank_digit)---> blank_digit
//
// Inputs
//   clk        : system clock
//   reset      : synchronous active-high reset
//   position   : measured shaft position in encoder counts (signed)
//   display    : display mode select (sw10)
//
// Outputs
//   degrees_bcd : four BCD digits for the 7-segment display
//   blank_digit : 7-segment digit blanking control bits
//////////////////////////////////////////////////////////////////////////////////


module angle_display_subsystem
    import disk_pkg::*;                             // shared constants and widths
    (
    input  logic                             clk,
    input  logic                             reset,
    input  logic signed [POSITION_WIDTH-1:0] position,
    input  logic                             display,
    
    output logic        [15:0]               degrees_bcd,
    output logic        [3:0]                blank_digit
    );
    
    logic        [15:0]               bcd_val;
    logic        [DEGREES_WIDTH-1:0]  degrees;
    
    //--------------------------------------------------------------------------
    // Display: position -> degrees -> BCD digits -> 7-segment display
    //--------------------------------------------------------------------------

    position_to_degrees POSITION_TO_DEGREES (
        .position(position),          // signed position, counts
        .degrees(degrees)             // angle within one revolution, 0 to 359
    );

    bin_to_bcd BIN_TO_BCD (
        .clk(clk),                    // system clock
        .reset(reset),                // synchronous reset
        .bin_in(bcd_val),             // 9-bit angle, zero-extended to 16 bits
        .bcd_out(degrees_bcd)         // four BCD digits, e.g. 0359
    );
    
    count_display COUNT_DISPLAY (
        .bin_val(bcd_val),
        .sw10(display),                  // switch
        .position(position),            // position
        .degree(degrees),               // degrees
        .blank_digit(blank_digit)
    );
endmodule
