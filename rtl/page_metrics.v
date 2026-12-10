
module page_metrics #(
    parameter XW=5,
    parameter YW=6
)(
    input wire clk,
    input wire rst,
    input wire page_start,
    input wire row_accepted,
    input wire [XW:0] width,
    input wire [XW:0] row_ink,
    input wire [XW:0] row_low_clip,
    input wire [XW:0] row_high_clip,
    input wire [XW:0] row_segments,
    input wire band_accepted,
    input wire [XW-1:0] band_left,
    input wire [XW-1:0] band_right,
    input wire [YW-1:0] band_first,
    input wire [YW-1:0] band_last,
    output reg [15:0] pixels,
    output reg [15:0] ink,
    output reg [15:0] low_clip,
    output reg [15:0] high_clip,
    output reg [15:0] segments,
    output reg [15:0] bands,
    output reg [YW:0] rows,
    output reg [YW:0] occupied_rows,
    output reg bbox_valid,
    output reg [XW-1:0] bbox_left,
    output reg [XW-1:0] bbox_right,
    output reg [YW-1:0] bbox_first,
    output reg [YW-1:0] bbox_last,
    output wire [7:0] quality
);
    wire [16:0] clipped = {1'b0,low_clip}+{1'b0,high_clip};
    wire [23:0] clipped_times_8 = {7'b0,clipped} << 3;
    wire [19:0] ink_times_16 = {4'b0,ink} << 4;
    wire [19:0] ink_times_2 = {4'b0,ink} << 1;
    assign quality = {4'b0, clipped_times_8 > pixels,
                        pixels != 0 && ink_times_2 > pixels,
                        pixels != 0 && ink_times_16 < pixels,
                        !bbox_valid};

    always @(posedge clk) begin
        if (rst || page_start) begin
            pixels <= 0;
            ink <= 0;
            low_clip <= 0;
            high_clip <= 0;
            segments <= 0;
            bands <= 0;
            rows <= 0;
            occupied_rows <= 0;
            bbox_valid <= 0;
            bbox_left <= 0;
            bbox_right <= 0;
            bbox_first <= 0;
            bbox_last <= 0;
        end else begin
            if (row_accepted) begin
                rows <= rows + 1'b1;
                pixels <= pixels + width;
                ink <= ink + row_ink;
                low_clip <= low_clip + row_low_clip;
                high_clip <= high_clip + row_high_clip;
                segments <= segments + row_segments;
                if (row_segments != 0)
                    occupied_rows <= occupied_rows + 1'b1;
            end
            if (band_accepted) begin
                bands <= bands + 1'b1;
                if (!bbox_valid) begin
                    bbox_left <= band_left;
                    bbox_right <= band_right;
                    bbox_first <= band_first;
                    bbox_last <= band_last;
                    bbox_valid <= 1;
                end else begin
                    if (band_left < bbox_left)
                        bbox_left <= band_left;
                    if (band_right > bbox_right)
                        bbox_right <= band_right;
                    if (band_first < bbox_first)
                        bbox_first <= band_first;
                    if (band_last > bbox_last)
                        bbox_last <= band_last;
                end
            end
        end
    end
endmodule
