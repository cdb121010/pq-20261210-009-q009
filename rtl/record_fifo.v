
module record_fifo #(
    parameter WIDTH=128,
    parameter DEPTH=4,
    parameter AW=2
)(
    input wire clk,
    input wire rst,
    input wire push,
    output wire push_ready,
    input wire [WIDTH-1:0] push_data,
    output wire pop_valid,
    input wire pop,
    output wire [WIDTH-1:0] pop_data,
    output reg [AW:0] count,
    output reg [AW:0] high_water
);
    reg [WIDTH-1:0] storage [0:DEPTH-1];
    reg [AW-1:0] head;
    reg [AW-1:0] tail;
    wire take = pop_valid && pop;
    wire put = push && push_ready;
    assign pop_valid = count != 0;
    assign push_ready = count < DEPTH || take;
    assign pop_data = pop_valid ? storage[head] : {WIDTH{1'b0}};

    always @(posedge clk) begin
        if (rst) begin
            head <= 0;
            tail <= 0;
            count <= 0;
            high_water <= 0;
        end else begin
            if (put) begin
                storage[tail] <= push_data;
                if (tail == DEPTH-1)
                    tail <= 0;
                else
                    tail <= tail + 1'b1;
            end
            if (take) begin
                if (head == DEPTH-1)
                    head <= 0;
                else
                    head <= head + 1'b1;
            end
            case ({put,take})
                2'b10: begin
                    count <= count + 1'b1;
                    if (count + 1'b1 > high_water)
                        high_water <= count + 1'b1;
                end
                2'b01: count <= count - 1'b1;
                default: count <= count;
            endcase
        end
    end
endmodule
