
module line_capture #(
    parameter COLS=32,
    parameter XW=5,
    parameter YW=6
)(
    input wire clk,
    input wire rst,
    input wire start,
    input wire cancel,
    input wire [XW:0] width,
    input wire [YW:0] height,
    input wire [7:0] threshold,
    input wire pixel_valid,
    output wire pixel_ready,
    input wire [7:0] pixel,
    input wire pixel_line_end,
    input wire pixel_page_end,
    output wire [XW-1:0] cal_col,
    input wire [7:0] cal_dark,
    input wire [7:0] cal_white,
    output reg row_valid,
    input wire row_ready,
    output reg [COLS-1:0] row_bits,
    output reg [YW-1:0] row_number,
    output reg [XW:0] row_low_clip,
    output reg [XW:0] row_high_clip,
    output reg row_last,
    output reg error_valid,
    output reg [3:0] error_code,
    output reg [XW-1:0] error_col,
    output reg [YW-1:0] error_row,
    output reg active,
    output reg exhausted
);
    reg [XW-1:0] x;
    reg [YW-1:0] y;
    reg [COLS-1:0] bits;
    reg [XW:0] low_clip;
    reg [XW:0] high_clip;
    reg [XW:0] active_width;
    reg [YW:0] active_height;
    reg [7:0] active_threshold;
    wire expected_line_end = {1'b0,x} + 1'b1 == active_width;
    wire expected_page_end = expected_line_end && {1'b0,y} + 1'b1 == active_height;
    wire ink;
    wire clipped_low;
    wire clipped_high;
    wire [7:0] relative;
    reg [COLS-1:0] next_bits;

    classifier normalize(
        .raw(pixel), .dark(cal_dark), .white(cal_white),
        .threshold(active_threshold), .ink(ink),
        .clipped_low(clipped_low), .clipped_high(clipped_high),
        .relative(relative)
    );

    assign cal_col = x;
    assign pixel_ready = active && !row_valid && !cancel;

    always @* begin
        next_bits = bits;
        next_bits[x] = ink;
    end

    always @(posedge clk) begin
        if (rst) begin
            active <= 0;
            exhausted <= 0;
            x <= 0;
            y <= 0;
            bits <= 0;
            low_clip <= 0;
            high_clip <= 0;
            active_width <= 0;
            active_height <= 0;
            active_threshold <= 0;
            row_valid <= 0;
            row_bits <= 0;
            row_number <= 0;
            row_low_clip <= 0;
            row_high_clip <= 0;
            row_last <= 0;
            error_valid <= 0;
            error_code <= 0;
            error_col <= 0;
            error_row <= 0;
        end else begin
            error_valid <= 0;
            exhausted <= 0;
            if (row_valid && row_ready)
                row_valid <= 0;
            if (cancel) begin
                active <= 0;
                row_valid <= 0;
                bits <= 0;
                x <= 0;
                low_clip <= 0;
                high_clip <= 0;
            end else if (start) begin
                x <= 0;
                y <= 0;
                bits <= 0;
                low_clip <= 0;
                high_clip <= 0;
                active_width <= width;
                active_height <= height;
                active_threshold <= threshold;
                active <= 1;
                row_valid <= 0;
            end else if (pixel_valid && pixel_ready) begin
                if (pixel_line_end != expected_line_end || pixel_page_end != expected_page_end) begin
                    active <= 0;
                    error_valid <= 1;
                    error_col <= x;
                    error_row <= y;
                    error_code <= pixel_line_end != expected_line_end ? 4'd1 : 4'd2;
                end else if (expected_line_end) begin
                    row_valid <= 1;
                    row_bits <= next_bits;
                    row_number <= y;
                    row_low_clip <= low_clip + clipped_low;
                    row_high_clip <= high_clip + clipped_high;
                    row_last <= expected_page_end;
                    bits <= 0;
                    low_clip <= 0;
                    high_clip <= 0;
                    x <= 0;
                    if (expected_page_end) begin
                        active <= 0;
                        exhausted <= 1;
                    end else begin
                        y <= y + 1'b1;
                    end
                end else begin
                    bits <= next_bits;
                    low_clip <= low_clip + clipped_low;
                    high_clip <= high_clip + clipped_high;
                    x <= x + 1'b1;
                end
            end
        end
    end
endmodule
