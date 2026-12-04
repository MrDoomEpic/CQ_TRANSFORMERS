// Each `send` pulse transmits, over the serial line,
// "There are N seconds left until the color changes" (or "There is 1 second left ...") + CR LF,
// with N = `secs` at the time of the pulse.
module status_message #(parameter CLKS_PER_BIT = 868) (
    input wire clk,
    input wire send,
    input wire [9:0] secs, // 0..999
    output wire tx
);
    localparam [8*10-1:0] M_ARE = "There are ";
    localparam [8*9-1:0] M_IS = "There is ";
    localparam [8*8-1:0] M_SECS = " seconds";
    localparam [8*7-1:0] M_SEC = " second";
    localparam [8*31-1:0] M_TAIL = {" left until the color changes", 8'h0D, 8'h0A};

    reg msg_on = 1'b0;    // a message is being sent
    reg [1:0] part = 0;   // 0: "There are/is ", 1: the number, 2: " second(s)", 3: the rest
    reg [4:0] idx = 0;    // character within the part
    reg [9:0] msg_n = 0;  // the number being reported

    wire one = (msg_n == 1);
    wire [3:0] dig2 = msg_n / 100, dig1 = (msg_n / 10) % 10, dig0 = msg_n % 10;
    wire [1:0] ndig = (msg_n >= 100) ? 2'd3 : (msg_n >= 10) ? 2'd2 : 2'd1;
    wire [1:0] pos = idx + 2'd3 - ndig; // digit being sent: 0 hundreds, 1 tens, 2 ones

    reg [7:0] ch;        // character to send next
    reg [4:0] part_len;  // characters in the current part
    always @* begin
        case (part)
            2'd0: begin
                part_len = one ? 5'd9 : 5'd10;
                ch = one ? M_IS[8*(8 - idx) +: 8] : M_ARE[8*(9 - idx) +: 8];
            end
            2'd1: begin
                part_len = ndig;
                ch = "0" + ((pos == 0) ? dig2 : (pos == 1) ? dig1 : dig0);
            end
            2'd2: begin
                part_len = one ? 5'd7 : 5'd8;
                ch = one ? M_SEC[8*(6 - idx) +: 8] : M_SECS[8*(7 - idx) +: 8];
            end
            default: begin
                part_len = 5'd31;
                ch = M_TAIL[8*(30 - idx) +: 8];
            end
        endcase
    end

    wire tx_busy;
    wire tx_go = msg_on && !tx_busy; // hand `ch` to the UART this cycle
    always @(posedge clk) begin
        if (send) begin
            msg_on <= 1'b1;
            part <= 2'd0;
            idx <= 0;
            msg_n <= secs;
        end else if (tx_go) begin
            if (idx == part_len - 1) begin
                idx <= 0;
                part <= part + 1'b1;
                if (part == 2'd3)
                    msg_on <= 1'b0;
            end else
                idx <= idx + 1'b1;
        end
    end

    uart_tx #(.CLKS_PER_BIT(CLKS_PER_BIT)) uart (
        .clk(clk), .start(tx_go), .data(ch), .tx(tx), .busy(tx_busy));
endmodule
