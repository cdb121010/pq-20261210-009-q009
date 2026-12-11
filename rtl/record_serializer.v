
// 通用记录串行器：把一条宽记录按 32 位字逐字交付。
// valid/ready 暂停期间，输出字与首尾标记保持稳定，不丢字。
module record_serializer #(
    parameter WIDTH = 192,
    parameter WORDS = WIDTH / 32,
    parameter MW = $clog2(WORDS)
)(
    input wire clk,
    input wire rst,
    input wire record_valid,
    output wire record_take,
    input wire [WIDTH-1:0] record_data,
    output wire out_valid,
    input wire out_ready,
    output wire [31:0] out_data,
    output wire out_first,
    output wire out_last
);
    reg active;
    reg [MW-1:0] idx;
    reg [WIDTH-1:0] holding;

    assign out_valid = active;
    assign record_take = !active && record_valid;
    assign out_first = active && idx == 0;
    assign out_last = active && idx == WORDS-1;
    assign out_data = holding[idx*32 +: 32];

    always @(posedge clk) begin
        if (rst) begin
            active <= 0;
            idx <= 0;
            holding <= 0;
        end else begin
            if (record_take) begin
                holding <= record_data;
                active <= 1;
                idx <= 0;
            end else if (active && out_ready) begin
                if (idx == WORDS-1) begin
                    active <= 0;
                    idx <= 0;
                end else begin
                    idx <= idx + 1'b1;
                end
            end
        end
    end
endmodule
