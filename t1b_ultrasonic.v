/*
# Team ID: 2305
# Project: MazeSolver Bot
# Module: Ultrasonic Distance Measurement
# Author: Rewritten Version (Modified from original by Sasi Kiran Pulapakura)
# Description:
#   This module interfaces an HC-SR04 ultrasonic sensor with an FPGA or microcontroller system.
#   It generates a trigger pulse, counts the duration of the echo signal, and outputs the
#   measured distance in millimeters. A signal is also provided when an obstacle is detected
#   within a certain range.
*/

module t1b_ultrasonic(
    input  wire clk_50M,          // 50 MHz input clock
    input  wire reset,          // Active-low reset
    input  wire echo_rx,          // Echo signal from the sensor
    output reg  trig,         // Trigger signal to the sensor
    output wire op,  // Indicates object within threshold
    output wire [15:0] distance_out // Output distance in millimeters
);

// ===================== PARAMETERS =====================
localparam integer INIT_DELAY_CYCLES = 50;        // Wait 1us for sensor stabilization
localparam integer TRIG_PULSE_CYCLES = 500;       // 10us trigger pulse duration
localparam integer MAX_ECHO_WAIT     = 600053;    // Echo timeout (12ms approx)
localparam integer MEASUREMENT_CYCLE = 600554;    // Full measurement cycle
localparam integer SOUND_SPEED_M_S   = 340;       // Speed of sound

// ===================== INTERNAL SIGNALS =====================
reg [21:0] main_counter = 0;
reg [16:0] echo_timer = 0;
reg [15:0] dist_buffer = 0;

reg init_done = 0;
reg echo_done = 0;

// Helper wires for timing and control logic
wire echo_end_detected = (!echo_rx && (echo_timer > 0) && !echo_done && (main_counter > TRIG_PULSE_CYCLES));
wire no_echo_flag      = (!echo_rx && (echo_timer == 0) && !echo_done && (main_counter > TRIG_PULSE_CYCLES));
wire [15:0] calc_dist  = (echo_timer * SOUND_SPEED_M_S) / 100000;  // Approx distance in mm

// Output assignments
assign distance_out = (no_echo_flag) ? 16'd0 : dist_buffer;
assign op = (dist_buffer > 0 && dist_buffer < 70);

// ===================== MAIN LOGIC =====================
always @(posedge clk_50M or negedge reset) begin
    if (!reset) begin
        trig <= 0;
        init_done <= 0;
        main_counter <= 0;
        echo_timer <= 0;
        dist_buffer <= 0;
        echo_done <= 0;
    end else begin
        if (!init_done) begin
            // Initial stabilization period
            trig <= 0;
            if (main_counter < INIT_DELAY_CYCLES)
                main_counter <= main_counter + 1;
            else begin
                init_done <= 1;
                main_counter <= 0;
            end
        end else begin
            // Trigger pulse generation
            if (main_counter < TRIG_PULSE_CYCLES)
                trig <= 1;
            else
                trig <= 0;

            // Measure echo duration
            if ((main_counter > TRIG_PULSE_CYCLES) && !echo_done) begin
                if (echo_rx) begin
                    if (echo_timer < MAX_ECHO_WAIT)
                        echo_timer <= echo_timer + 1;
                end else
                    echo_done <= 1;  // Echo pulse completed
            end

            // Distance update logic
            if (echo_end_detected)
                dist_buffer <= calc_dist;
            else if (no_echo_flag)
                dist_buffer <= 0;

            // Reset after one complete measurement cycle
            if (main_counter == MEASUREMENT_CYCLE - 1) begin
                main_counter <= 0;
                echo_timer <= 0;
                echo_done <= 0;
            end else
                main_counter <= main_counter + 1;
        end
    end
end

endmodule