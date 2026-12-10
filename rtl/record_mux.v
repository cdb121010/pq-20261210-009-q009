
module record_mux (
    input wire [15:0] page_id,
    input wire [15:0] generation,
    input wire accepting,
    input wire push_ready,
    output reg push,
    output reg [191:0] payload,
    input wire seg_valid,
    output reg seg_ready,
    input wire [4:0] seg_left,
    input wire [4:0] seg_right,
    input wire [5:0] seg_y,
    input wire [5:0] seg_ink,
    input wire line_valid,
    input wire line_gate,
    output reg line_ready,
    input wire [5:0] line_y,
    input wire [5:0] line_ink,
    input wire [5:0] line_low,
    input wire [5:0] line_high,
    input wire [5:0] line_segments,
    input wire band_valid,
    output reg band_ready,
    input wire [4:0] band_left,
    input wire [4:0] band_right,
    input wire [5:0] band_first,
    input wire [5:0] band_last,
    input wire [15:0] band_ink,
    input wire [15:0] band_segments,
    input wire [6:0] band_lines,
    input wire receipt_valid,
    output reg receipt_ready,
    input wire receipt_failed,
    input wire [3:0] failure_code,
    input wire [4:0] failure_col,
    input wire [5:0] failure_row,
    input wire [15:0] pixels,
    input wire [15:0] ink,
    input wire [15:0] low_clip,
    input wire [15:0] high_clip,
    input wire [15:0] segments,
    input wire [15:0] bands,
    input wire [6:0] rows,
    input wire [6:0] occupied_rows,
    input wire [7:0] quality,
    input wire bbox_valid,
    input wire [4:0] bbox_left,
    input wire [4:0] bbox_right,
    input wire [5:0] bbox_first,
    input wire [5:0] bbox_last,
    output reg select_receipt
);
    localparam SEGMENT=8'h01, LINE=8'h02, BAND=8'h03, PAGE=8'h04, FAILURE=8'h05;
    reg [31:0] body0, body1, body2, body3;
    reg [7:0] kind;
    reg [7:0] flags;

    always @* begin
        push = 0;
        seg_ready = 0;
        line_ready = 0;
        band_ready = 0;
        receipt_ready = 0;
        select_receipt = 0;
        body0 = 0;
        body1 = 0;
        body2 = 0;
        body3 = 0;
        kind = 0;
        flags = 0;
        if (receipt_valid) begin
            kind = receipt_failed ? FAILURE : PAGE;
            flags = receipt_failed ? {4'b0,failure_code} : quality;
            body0 = {pixels,ink};
            body1 = {low_clip,high_clip};
            if (receipt_failed)
                body2 = {1'b0,rows,2'b0,failure_row,3'b0,failure_col,8'b0};
            else
                body2 = {1'b0,rows,1'b0,occupied_rows,2'b0,bbox_first,2'b0,bbox_last};
            body3 = {segments,bands};
            push = 1;
            receipt_ready = push_ready;
            select_receipt = 1;
        end else if (accepting) begin
            if (band_valid) begin
                kind = BAND;
                body0 = {3'b0,band_left,3'b0,band_right,2'b0,band_first,2'b0,band_last};
                body1 = {band_ink,band_segments};
                body2 = {25'b0,band_lines};
                push = 1;
                band_ready = push_ready;
            end else if (seg_valid) begin
                kind = SEGMENT;
                body0 = {3'b0,seg_left,3'b0,seg_right,2'b0,seg_y,2'b0,seg_ink};
                push = 1;
                seg_ready = push_ready;
            end else if (line_valid && line_gate) begin
                kind = LINE;
                body0 = {2'b0,line_y,2'b0,line_ink,2'b0,line_segments,8'd0};
                body1 = {10'b0,line_low,10'b0,line_high};
                push = 1;
                line_ready = push_ready;
            end
        end
        payload = {
            body3,
            body2,
            body1,
            body0,
            generation,
            page_id,
            kind,flags,
            select_receipt && !receipt_failed ?
                {3'b0,bbox_left,3'b0,bbox_right} :
                select_receipt && receipt_failed ? {8'b0,failure_code,4'b0} : 16'd0
        };
    end
endmodule
