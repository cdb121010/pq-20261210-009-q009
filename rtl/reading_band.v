
module reading_band #(
    parameter XW=5,
    parameter YW=6
)(
    input wire clk,
    input wire rst,
    input wire page_start,
    input wire cancel,
    input wire segment_valid,
    input wire [XW-1:0] segment_left,
    input wire [XW-1:0] segment_right,
    input wire [XW:0] segment_ink,
    input wire [YW-1:0] segment_row,
    input wire line_valid,
    output wire line_ready,
    input wire [YW-1:0] line_number,
    input wire line_last,
    input wire [YW:0] gap_limit,
    output reg band_valid,
    input wire band_ready,
    output reg [XW-1:0] band_left,
    output reg [XW-1:0] band_right,
    output reg [YW-1:0] band_first,
    output reg [YW-1:0] band_last,
    output reg [15:0] band_ink,
    output reg [15:0] band_segments,
    output reg [YW:0] band_lines,
    output reg finished
);
    reg row_nonempty;
    reg [XW-1:0] left;
    reg [XW-1:0] right;
    reg [15:0] ink;
    reg [15:0] segments;
    reg current;
    reg [XW-1:0] group_left;
    reg [XW-1:0] group_right;
    reg [YW-1:0] group_first;
    reg [YW-1:0] group_last;
    reg [15:0] group_ink;
    reg [15:0] group_segments;
    reg [YW:0] group_lines;
    reg pending_end;
    reg end_after_band;
    wire [YW:0] distance = {1'b0,line_number} - {1'b0,group_last};
    wire close_on_blank = current && !row_nonempty && (line_last || distance > gap_limit);
    wire close_on_ink = row_nonempty && line_last;
    assign line_ready = !band_valid && !pending_end;

    task emit_current;
        begin
            band_valid <= 1;
            band_left <= group_left;
            band_right <= group_right;
            band_first <= group_first;
            band_last <= group_last;
            band_ink <= group_ink;
            band_segments <= group_segments;
            band_lines <= group_lines;
            current <= 0;
        end
    endtask

    always @(posedge clk) begin
        if (rst || page_start || cancel) begin
            row_nonempty <= 0;
            left <= 0;
            right <= 0;
            ink <= 0;
            segments <= 0;
            current <= 0;
            group_left <= 0;
            group_right <= 0;
            group_first <= 0;
            group_last <= 0;
            group_ink <= 0;
            group_segments <= 0;
            group_lines <= 0;
            band_valid <= 0;
            band_left <= 0;
            band_right <= 0;
            band_first <= 0;
            band_last <= 0;
            band_ink <= 0;
            band_segments <= 0;
            band_lines <= 0;
            finished <= 0;
            pending_end <= 0;
            end_after_band <= 0;
        end else begin
            finished <= 0;
            if (band_valid && band_ready) begin
                band_valid <= 0;
                if (end_after_band) begin
                    finished <= 1;
                    end_after_band <= 0;
                end
            end
            if (segment_valid) begin
                if (!row_nonempty) begin
                    left <= segment_left;
                    right <= segment_right;
                    ink <= segment_ink;
                    segments <= 1;
                end else begin
                    if (segment_left < left)
                        left <= segment_left;
                    if (segment_right > right)
                        right <= segment_right;
                    ink <= ink + segment_ink;
                    segments <= segments + 1'b1;
                end
                row_nonempty <= 1;
            end
            if (pending_end && !band_valid) begin
                emit_current();
                pending_end <= 0;
                end_after_band <= 1;
            end else if (line_valid && line_ready) begin
                if (row_nonempty) begin
                    if (!current) begin
                        group_left <= left;
                        group_right <= right;
                        group_first <= line_number;
                        group_last <= line_number;
                        group_ink <= ink;
                        group_segments <= segments;
                        group_lines <= 1;
                    end else begin
                        if (left < group_left)
                            group_left <= left;
                        if (right > group_right)
                            group_right <= right;
                        group_last <= line_number;
                        group_ink <= group_ink + ink;
                        group_segments <= group_segments + segments;
                        group_lines <= group_lines + 1'b1;
                    end
                    current <= 1;
                    if (close_on_ink)
                        pending_end <= 1;
                end else if (close_on_blank) begin
                    emit_current();
                    end_after_band <= line_last;
                end else if (line_last) begin
                    finished <= 1;
                end
                row_nonempty <= 0;
                ink <= 0;
                segments <= 0;
            end
        end
    end
endmodule
