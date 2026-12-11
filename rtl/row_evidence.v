
// 行证据采集：同一次像素扫描同时产出两份可核对的证据。
//
// 低分辨率预览：把相邻 PREV_BLOCK 列合成一个预览块，块内任一墨迹列即计块墨迹，
//   再由块坐标推出粗框（含块宽舍入）。细竖笔画可能整列落在一个本未被点亮的块内，
//   因此低分辨率框天然允许暂时缺失或被舍入，它只供屏幕粗略定位。
// 高分辨率裁切：crop_left/crop_right 只由逐列全分辨率墨迹极值（有证原始范围）更新，
//   完全不读取低分辨率结果。无论低分辨率框如何舍入或缺失，有证的原始裁切范围都不会被缩小。
//   同时保存本行全部原始灰度，供朗读端回查细笔画，而不是只能拿到一份不可回查的结论。
module row_evidence #(
    parameter COLS = 32,
    parameter XW = 5,
    parameter YW = 6,
    parameter PREV_BLOCK = 2,
    parameter BLOCKS = COLS / PREV_BLOCK,
    parameter BW = $clog2(BLOCKS)
)(
    input wire clk,
    input wire rst,
    input wire start,                 // 新页/重扫会话开始
    input wire [XW:0] width,
    input wire [YW:0] height,
    input wire [7:0] threshold,
    input wire pixel_valid,
    output wire pixel_ready,
    input wire [7:0] pixel,
    input wire pixel_line_end,
    input wire pixel_page_end,
    output reg frame_valid,
    input wire frame_take,          // 顶层单周期应答：帧已处置（接收或丢弃），放行下一帧
    output reg [COLS-1:0] frame_ink,
    output reg [COLS*8-1:0] frame_gray,  // 打包灰度：字节 x 为第 x 列原始灰度
    output reg [XW-1:0] frame_x,
    output reg [YW-1:0] frame_row,
    output reg [XW:0] frame_crop_left,
    output reg [XW:0] frame_crop_right,
    output reg frame_has_ink,
    output reg [BLOCKS-1:0] frame_blocks,
    output reg [XW:0] frame_box_left,
    output reg [XW:0] frame_box_right,
    output reg frame_box_valid,
    output reg frame_last,
    output reg error_valid,
    output reg [3:0] error_code,
    output reg [XW-1:0] error_col,
    output reg [YW-1:0] error_row,
    output reg active,
    output reg exhausted,
    output wire frame_take_q      // 暴露打拍后的帧应答，供顶层识别帧呈现首拍
);
    localparam LOAD = 2'd0, RUN = 2'd1, HOLD = 2'd2;
    reg [1:0] state;
    reg take_q;          // frame_take 打一拍，保证帧至少完整呈现一个周期才放行
    assign frame_take_q = take_q;
    reg [XW-1:0] x;
    reg [YW-1:0] y;
    reg [COLS-1:0] ink_bits;
    reg [7:0] gray_mem [0:COLS-1];
    reg [XW:0] crop_left;
    reg [XW:0] crop_right;
    reg has_ink;
    reg [BLOCKS-1:0] block_ink;
    reg [XW:0] active_width;
    reg [YW:0] active_height;
    reg [7:0] active_threshold;

    wire expected_line_end = {1'b0,x} + 1'b1 == active_width;
    wire expected_page_end = expected_line_end && {1'b0,y} + 1'b1 == active_height;
    wire ink = pixel <= active_threshold;
    wire [BW-1:0] block_index = x[XW-1:1];
    // 当前像素所在块的块向量（上下文位宽 BLOCKS）
    wire [BLOCKS-1:0] block_set =
        ink ? (({BLOCKS{1'b0}} | 1'b1) << block_index) : {BLOCKS{1'b0}};
    // 本行完整块证据：已累计块 OR 当前像素块
    wire [BLOCKS-1:0] line_blocks = block_ink | block_set;

    integer g;
    assign pixel_ready = active && state == RUN;

    // 行末组合推导低分辨率框（只依赖块证据，不接触高分辨率极值）
    integer b;
    reg found;
    reg [BW-1:0] blk_first, blk_last;
    always @* begin
        found = 1'b0;
        blk_first = 0;
        blk_last = 0;
        for (b = 0; b < BLOCKS; b = b + 1) begin
            if (line_blocks[b]) begin
                if (!found) begin
                    blk_first = b[BW-1:0];
                    found = 1'b1;
                end
                blk_last = b[BW-1:0];
            end
        end
    end

    always @(posedge clk) begin
        if (rst) begin
            state <= LOAD;
            take_q <= 0;
            active <= 0;
            exhausted <= 0;
            x <= 0; y <= 0;
            ink_bits <= 0;
            crop_left <= 0; crop_right <= 0;
            has_ink <= 0;
            block_ink <= 0;
            active_width <= 0; active_height <= 0; active_threshold <= 0;
            frame_valid <= 0;
            frame_ink <= 0;
            frame_x <= 0; frame_row <= 0;
            frame_crop_left <= 0; frame_crop_right <= 0;
            frame_has_ink <= 0;
            frame_blocks <= 0;
            frame_box_left <= 0; frame_box_right <= 0;
            frame_box_valid <= 0;
            frame_last <= 0;
            error_valid <= 0; error_code <= 0;
            error_col <= 0; error_row <= 0;
            for (g = 0; g < COLS; g = g + 1)
                gray_mem[g] <= 8'd0;
        end else begin
            error_valid <= 0;
            exhausted <= 0;
            take_q <= frame_take;
            if (start && !active) begin
                // 先进入 LOAD：此时顶层参数端口在下一时钟沿已稳定，再锁存
                state <= LOAD;
                active <= 1;
                x <= 0; y <= 0;
                ink_bits <= 0;
                crop_left <= 0; crop_right <= 0;
                has_ink <= 0;
                block_ink <= 0;
                frame_valid <= 0;
                error_valid <= 0;
            end else if (active) begin
                if (state == LOAD) begin
                    // 参数端口已稳定（顶层 FSM 已锁存一拍）
                    active_width <= width;
                    active_height <= height;
                    active_threshold <= threshold;
                    state <= RUN;
                end else if (state == HOLD) begin
                    if (take_q) begin
                        frame_valid <= 0;
                        if (frame_last) begin
                            active <= 0;
                            exhausted <= 1;
                            state <= LOAD;
                        end else begin
                            state <= RUN;
                            y <= y + 1'b1;
                            x <= 0;
                            ink_bits <= 0;
                            crop_left <= 0; crop_right <= 0;
                            has_ink <= 0;
                            block_ink <= 0;
                        end
                    end
                end else if (pixel_valid && pixel_ready) begin
                    if (pixel_line_end != expected_line_end ||
                        pixel_page_end != expected_page_end) begin
                        active <= 0;
                        state <= LOAD;
                        error_valid <= 1;
                        error_col <= x;
                        error_row <= y;
                        error_code <= pixel_line_end != expected_line_end ? 4'd1 : 4'd2;
                        frame_valid <= 0;
                    end else begin
                        gray_mem[x] <= pixel;
                        ink_bits[x] <= ink;
                        // 高分辨率证据：逐列极值，独立于任何降采样
                        if (ink) begin
                            if (!has_ink)
                                crop_left <= {1'b0,x};
                            crop_right <= {1'b0,x};
                            has_ink <= 1;
                        end
                        block_ink[block_index] <= block_ink[block_index] | ink;
                        if (expected_line_end) begin
                            frame_valid <= 1;
                            frame_ink <= ink_bits;
                            frame_x <= x;
                            frame_row <= y;
                            frame_crop_left <= crop_left;
                            frame_crop_right <= crop_right;
                            frame_has_ink <= has_ink || ink;
                            frame_blocks <= line_blocks;
                            frame_box_valid <= found;
                            frame_box_left <= found ?
                                ({1'b0,blk_first} << 1) : 0;
                            frame_box_right <= found ?
                                ((({1'b0,blk_last} + 1'b1) << 1) - 1'b1) : 0;
                            frame_last <= expected_page_end;
                            state <= HOLD;
                        end else begin
                            x <= x + 1'b1;
                        end
                    end
                end
            end
        end
    end

    // 灰度行在帧有效期间保持可组合读出（打包为 256 位，字节 x = 第 x 列）
    genvar gi;
    generate
        for (gi = 0; gi < COLS; gi = gi + 1) begin : gray_out
            always @* frame_gray[gi*8 +: 8] = gray_mem[gi];
        end
    endgenerate
endmodule
