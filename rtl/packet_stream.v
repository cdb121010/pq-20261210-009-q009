
module packet_stream (
    input wire clk,
    input wire rst,
    input wire record_valid,
    output wire record_take,
    input wire [191:0] record_data,
    output wire out_valid,
    input wire out_ready,
    output reg [31:0] out_data,
    output wire out_first,
    output wire out_last,
    output wire idle,
    output reg [31:0] transmitted
);
    reg active;
    reg [2:0] word_index;
    reg [191:0] holding;
    assign out_valid = active;
    assign idle = !active;
    assign record_take = !active && record_valid;
    assign out_first = active && word_index == 0;
    assign out_last = active && word_index == 5;
    always @* begin
        case (word_index)
            0: out_data = holding[31:0];
            1: out_data = holding[63:32];
            2: out_data = holding[95:64];
            3: out_data = holding[127:96];
            4: out_data = holding[159:128];
            5: out_data = holding[191:160];
            default: out_data = 0;
        endcase
    end
    always @(posedge clk) begin
        if (rst) begin
            active <= 0;
            word_index <= 0;
            holding <= 0;
            transmitted <= 0;
        end else begin
            if (record_take) begin
                holding <= record_data;
                active <= 1;
                word_index <= 0;
            end else if (active && out_ready) begin
                if (word_index == 5) begin
                    active <= 0;
                    transmitted <= transmitted + 1'b1;
                end else begin
                    word_index <= word_index + 1'b1;
                end
            end
        end
    end
endmodule
