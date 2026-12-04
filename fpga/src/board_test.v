// Basic board test for Digilent Nexys A7 (Artix-7)
//  - LED[7:0]  mirror SW[7:0]          (checks inputs)
//  - LED[15:8] binary counter ~4 Hz    (checks clock + logic)
//  - CPU_RESETN (active-low button) clears the counter
module board_test (
    input  wire        CLK100MHZ,
    input  wire        CPU_RESETN,
    input  wire [15:0] SW,
    output wire [15:0] LED
);
    reg [32:0] cnt = 0;

    always @(posedge CLK100MHZ) begin
        if (!CPU_RESETN)
            cnt <= 0;
        else
            cnt <= cnt + 1;
    end

    assign LED[7:0]  = SW[7:0];
    assign LED[15:8] = cnt[32:25];   // bit 25 toggles ~1.5 Hz at 100 MHz
endmodule
