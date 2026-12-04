module button #(parameter DEBOUNCE = 1_000_000) (
    input wire clk,
    input wire in,
    output reg pressed = 1'b0
);
    reg [1:0] sync = 2'b00;
    reg level = 1'b0;
    reg [$clog2(DEBOUNCE)-1:0] cnt = 0;
    always @(posedge clk) begin
        sync <= {sync[0], in};
        pressed <= 1'b0;
        if (sync[1] == level)
            cnt <= 0;
        else if (cnt == DEBOUNCE - 1) begin
            cnt <= 0;
            level <= sync[1];
            pressed <= sync[1];
        end else
            cnt <= cnt + 1'b1;
    end
endmodule
