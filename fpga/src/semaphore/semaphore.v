// Traffic light on a VGA monitor, Digilent Nexys A7.
//   BTNC: switch between automatic and manual mode
//   BTNR: manual mode: next colour
//   Serial: in automatic mode, a countdown message every second
module semaphore #(
    parameter CLK_HZ = 100_000_000, // must match -period in constr/semaphore.xdc
    parameter BAUD = 115_200,       // serial port speed (8 data bits, no parity, 1 stop bit)
    parameter RED_S = 60,           // seconds each colour lasts in automatic mode (1..999)
    parameter GREEN_S = 60,
    parameter YELLOW_S = 5
) (
    input wire CLK100MHZ,
    input wire CPU_RESETN,    // reset: red, automatic mode
    input wire BTNC,          // switch between automatic and manual mode
    input wire BTNR,          // manual mode: next colour
    output wire UART_RXD_OUT, // serial to the laptop (named from the USB chip's side: its RX)
    output wire [15:0] LED,   // LD15: manual mode; LD0-LD2: colour bar (red 1 lit, yellow 2, green 3)
    output wire [3:0] VGA_R,
    output wire [3:0] VGA_G,
    output wire [3:0] VGA_B,
    output wire VGA_HS,
    output wire VGA_VS
);
    reg [1:0] rst_sync = 2'b00;
    always @(posedge CLK100MHZ)
        rst_sync <= {rst_sync[0], CPU_RESETN};
    wire rst_n = rst_sync[1];

    reg [1:0] div = 0;
    always @(posedge CLK100MHZ)
        div <= div + 1'b1;
    wire pix = (div == 2'd0); // 25 MHz pixel rate

    // ---------------- buttons ----------------
    wire mode_press, next_press; // one-cycle pulses, 10 ms debounce
    button #(.DEBOUNCE(CLK_HZ / 100)) btn_mode (.clk(CLK100MHZ), .in(BTNC), .pressed(mode_press));
    button #(.DEBOUNCE(CLK_HZ / 100)) btn_next (.clk(CLK100MHZ), .in(BTNR), .pressed(next_press));

    // ---------------- light sequence ----------------
    wire red_on, yel_on, grn_on, manual_on, second_start;
    wire [9:0] secs_left;
    light_controller #(.CLK_HZ(CLK_HZ), .RED_S(RED_S), .GREEN_S(GREEN_S), .YELLOW_S(YELLOW_S)) ctrl (
        .clk(CLK100MHZ), .rst_n(rst_n), .toggle_mode(mode_press), .advance(next_press),
        .red(red_on), .yellow(yel_on), .green(grn_on), .manual_mode(manual_on),
        .secs_left(secs_left), .second_start(second_start));

    // ---------------- LEDs ----------------
    assign LED = {manual_on, 12'b0, grn_on, yel_on | grn_on, red_on | yel_on | grn_on};

    // ---------------- serial countdown ----------------
    status_message #(.CLKS_PER_BIT(CLK_HZ / BAUD)) msg (
        .clk(CLK100MHZ), .send(second_start), .secs(secs_left), .tx(UART_RXD_OUT));

    // ---------------- picture ----------------
    wire [9:0] h, v;
    wire visible, hsync, vsync;
    vga_timing vga (.clk(CLK100MHZ), .pix(pix), .h(h), .v(v), .visible(visible), .hsync(hsync), .vsync(vsync));

    scene draw (
        .clk(CLK100MHZ), .pix(pix), .h(h), .v(v), .visible(visible), .hsync(hsync), .vsync(vsync),
        .red_on(red_on), .yel_on(yel_on), .grn_on(grn_on),
        .vga_r(VGA_R), .vga_g(VGA_G), .vga_b(VGA_B), .vga_hs(VGA_HS), .vga_vs(VGA_VS));
endmodule
