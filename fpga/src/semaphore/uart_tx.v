// Serial transmitter, 8N1: idle high, start bit 0, 8 data bits LSB first, stop bit 1.
// Pulse `start` while `busy` is low to send `data`.
module uart_tx #(parameter CLKS_PER_BIT = 868) (
    input wire clk,
    input wire start,
    input wire [7:0] data,
    output reg tx = 1'b1,
    output wire busy
);
    reg [9:0] frame = 10'h3FF; // bits still to send, LSB first
    reg [3:0] bits = 0;        // how many
    reg [$clog2(CLKS_PER_BIT)-1:0] cnt = 0;
    assign busy = (bits != 0);
    always @(posedge clk) begin
        if (bits == 0) begin
            tx <= 1'b1;
            if (start) begin
                frame <= {1'b1, data, 1'b0};
                bits <= 4'd10;
                cnt <= 0;
            end
        end else begin
            tx <= frame[0];
            if (cnt == CLKS_PER_BIT - 1) begin
                cnt <= 0;
                frame <= {1'b1, frame[9:1]};
                bits <= bits - 1'b1;
            end else
                cnt <= cnt + 1'b1;
        end
    end
endmodule
