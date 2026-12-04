// Traffic light sequence: red -> green -> yellow -> red.
// Automatic mode: each colour lasts a whole number of seconds.
// Manual mode: the colour changes only on `advance`.
// Switching mode restarts the current colour's full time.
module light_controller #(
    parameter CLK_HZ = 100_000_000,
    parameter RED_S = 60, // seconds per colour in automatic mode (1..999)
    parameter GREEN_S = 60,
    parameter YELLOW_S = 5
) (
    input wire clk,
    input wire rst_n,         // synchronous, active low: red, automatic mode
    input wire toggle_mode,   // one-cycle pulse: automatic <-> manual
    input wire advance,       // one-cycle pulse: next colour (manual mode only)
    output wire red,
    output wire yellow,
    output wire green,
    output wire manual_mode,
    output wire [9:0] secs_left, // whole seconds left for the current colour
    output wire second_start     // one-cycle pulse at the start of each second in automatic mode
);
    localparam [1:0] S_RED = 2'd0, S_GREEN = 2'd1, S_YELLOW = 2'd2;
    localparam MAX_S = (RED_S > GREEN_S) ? ((RED_S > YELLOW_S) ? RED_S : YELLOW_S)
                                         : ((GREEN_S > YELLOW_S) ? GREEN_S : YELLOW_S);
    localparam SECS_W = $clog2(MAX_S + 1); // bits for 0 .. MAX_S
    localparam TICK_W = $clog2(CLK_HZ);    // bits for 0 .. CLK_HZ-1

    function [SECS_W-1:0] secs_of(input [1:0] s);
        secs_of = (s == S_GREEN) ? GREEN_S : (s == S_YELLOW) ? YELLOW_S : RED_S;
    endfunction

    reg [1:0] state = S_RED;
    reg manual = 1'b0;
    reg [TICK_W-1:0] tick = 0;     // clock cycles into the current second
    reg [SECS_W-1:0] secs = RED_S; // whole seconds left for the current colour
    wire [1:0] next_state = (state == S_RED) ? S_GREEN : (state == S_GREEN) ? S_YELLOW : S_RED;

    always @(posedge clk) begin
        if (!rst_n) begin
            state <= S_RED;
            manual <= 1'b0;
            tick <= 0;
            secs <= RED_S;
        end else if (toggle_mode) begin
            manual <= !manual;
            tick <= 0;
            secs <= secs_of(state);
        end else if (manual) begin
            if (advance)
                state <= next_state;
        end else if (tick == CLK_HZ - 1) begin
            tick <= 0;
            if (secs == 1) begin
                state <= next_state;
                secs <= secs_of(next_state);
            end else
                secs <= secs - 1'b1;
        end else
            tick <= tick + 1'b1;
    end

    assign red = (state == S_RED);
    assign yellow = (state == S_YELLOW);
    assign green = (state == S_GREEN);
    assign manual_mode = manual;
    assign secs_left = secs;
    // tick sits at 0 in manual mode, so this fires on the first cycle back in automatic mode too
    assign second_start = rst_n && !manual && !toggle_mode && (tick == 0);
endmodule
