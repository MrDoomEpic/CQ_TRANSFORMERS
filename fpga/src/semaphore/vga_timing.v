// 640x480 @ 60 Hz VGA timing. The counters advance once per `pix` pulse (25 MHz).
module vga_timing (
    input wire clk,
    input wire pix,
    output reg [9:0] h = 0, // column 0..799, visible 0..639
    output reg [9:0] v = 0, // row 0..524, visible 0..479
    output wire visible,
    output wire hsync,      // active low
    output wire vsync       // active low
);
    localparam H_VIS = 640;
    localparam H_FP = 16;
    localparam H_SYNC = 96;
    localparam H_TOT = 800;

    localparam V_VIS = 480;
    localparam V_FP = 10;
    localparam V_SYNC = 2;
    localparam V_TOT = 525;

    always @(posedge clk) if (pix) begin
        if (h == H_TOT - 1) begin
            h <= 0;
            v <= (v == V_TOT - 1) ? 10'd0 : v + 1'b1;
        end else
            h <= h + 1'b1;
    end

    assign visible = (h < H_VIS) && (v < V_VIS);
    assign hsync = ~((h >= H_VIS + H_FP) && (h < H_VIS + H_FP + H_SYNC));
    assign vsync = ~((v >= V_VIS + V_FP) && (v < V_VIS + V_FP + V_SYNC));
endmodule
