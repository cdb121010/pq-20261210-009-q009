
// 双路行读扫描器：同一次扫描同时交付低分辨率定位（预览）与可核对的高分辨率裁切（朗读）。
//
// 不变量：
//  1) 高分辨率裁切范围只来自全分辨率逐列墨迹证据（row_evidence 的 crop_*），
//     低分辨率框的块舍入或暂时缺失永远不会缩小有证的原始裁切范围。
//  2) 预览与裁切是两条独立有界通道：各自 FIFO、各自 ready、各自软复位 flush。
//     一路暂停或到达存储上限，不阻塞另一路交付已经证实的帧。
//  3) 到达有界存储上限时该路显式丢弃并记账，页收据给出哪一路仍完整、
//     哪一段（首/末行）必须重扫；重扫帧带原页号与重扫标志，凭帧序号可回查。
//  4) 每帧带单调帧序号，valid/ready 暂停期间所有字与标记保持稳定。
module dual_scanner #(
    parameter COLS = 32,
    parameter XW = 5,
    parameter YW = 6,
    parameter PREV_FIFO_DEPTH = 4,
    parameter CROP_FIFO_DEPTH = 4,
    parameter PREV_AW = 2,
    parameter CROP_AW = 2,
    parameter BLOCKS = COLS / 2,
    parameter BW = $clog2(BLOCKS)
)(
    input wire clk,
    input wire rst,

    // 页请求
    input wire page_request,
    output wire page_ready,
    input wire [15:0] page_tag,
    input wire [XW:0] page_width,
    input wire [YW:0] page_height,
    input wire [7:0] page_threshold,
    input wire page_abort,
    output wire page_busy,
    output wire page_rejected,

    // 重扫请求（仅在空闲时受理）：针对上一页 [rescan_first..rescan_last] 行补扫
    input wire rescan_request,
    input wire [YW-1:0] rescan_first,
    input wire [YW-1:0] rescan_last,
    output wire rescan_accepted,

    // 像素输入（同一次扫描喂给两条通路）
    input wire sample_valid,
    output wire sample_ready,
    input wire [7:0] sample_gray,
    input wire sample_end_line,
    input wire sample_end_page,

    // 预览通道（低分辨率框）——独立暂停
    output wire prev_valid,
    input wire prev_ready,
    output wire [31:0] prev_data,
    output wire prev_first,
    output wire prev_last,
    input wire prev_flush,

    // 裁切通道（高分辨率原始灰度+墨迹）——独立暂停
    output wire crop_valid,
    input wire crop_ready,
    output wire [31:0] crop_data,
    output wire crop_first,
    output wire crop_last,
    input wire crop_flush,

    // 存储上限事件（每路各自单周期脉冲）
    output wire prev_overflow,
    output wire crop_overflow,

    // 诊断
    input wire [4:0] status_addr,
    output reg [31:0] status_data
);
    localparam PREV_W = 128;   // 预览记录 4 字
    localparam CROP_W = 384;   // 裁切记录 12 字

    // ---- 页/重扫会话状态 ----
    localparam S_IDLE = 2'd0, S_RUN = 2'd1, S_END = 2'd2, S_FAULT = 2'd3;
    reg [1:0] state;
    reg [15:0] tag;
    reg [XW:0] width;
    reg [YW:0] height;
    reg [7:0] threshold;
    reg rescan_mode;
    reg [YW-1:0] rescan_lo, rescan_hi;
    reg [15:0] last_tag;
    reg [XW:0] last_width;
    reg [YW:0] last_height;
    reg [7:0] last_threshold;
    reg [YW-1:0] last_first, last_last;
    reg last_rescan;
    reg rejected;
    reg rescan_ack;
    reg [3:0] fault_code;
    reg receipt_kind_failed;
    reg prev_active;        // 上一周期证据模块处于会话中

    wire legal = page_width != 0 && page_width <= COLS &&
                 page_height != 0 &&
                 page_threshold != 0 && page_threshold != 255;
    wire rescan_legal = rescan_request && state == S_IDLE &&
                        ({1'b0,rescan_first} <= {1'b0,last_last}) &&
                        ({1'b0,rescan_last}  <= {1'b0,last_last}) &&
                        (rescan_first <= rescan_last);
    assign page_ready = state == S_IDLE && !rescan_request;
    assign page_busy = state != S_IDLE;
    assign page_rejected = rejected;
    assign rescan_accepted = rescan_ack;

    // ---- 证据采集 ----
    wire ev_start, ev_ready, ev_valid, ev_last, ev_error, ev_exhausted, ev_active;
    wire evidence_take_q;
    // start 与 FSM 进 RUN 同拍；证据模块在 LOAD 态锁存已稳定的参数端口
    assign ev_start = (state == S_IDLE) &&
                      ((page_request && page_ready && legal && !page_abort) ||
                       rescan_legal);
    wire frame_take = ev_valid && (state == S_RUN);
    wire [COLS-1:0] ev_ink;
    wire [COLS*8-1:0] ev_gray;
    wire [XW-1:0] ev_x;
    wire [YW-1:0] ev_row;
    wire [XW:0] ev_crop_left, ev_crop_right, ev_box_left, ev_box_right;
    wire ev_has_ink, ev_box_valid;
    wire [BLOCKS-1:0] ev_blocks;
    wire [3:0] ev_error_code;
    wire [XW-1:0] ev_error_col;
    wire [YW-1:0] ev_error_row;

    assign sample_ready = ev_ready && state == S_RUN;

    row_evidence #(.COLS(COLS), .XW(XW), .YW(YW), .PREV_BLOCK(2), .BLOCKS(BLOCKS)) evidence (
        .clk(clk),
        .rst(rst),
        .start(ev_start),
        .width(width),
        .height(height),
        .threshold(threshold),
        .pixel_valid(sample_valid && state == S_RUN),
        .pixel_ready(ev_ready),
        .pixel(sample_gray),
        .pixel_line_end(sample_end_line),
        .pixel_page_end(sample_end_page),
        .frame_valid(ev_valid),
        .frame_take(frame_take),
        .frame_ink(ev_ink),
        .frame_gray(ev_gray),
        .frame_x(ev_x),
        .frame_row(ev_row),
        .frame_crop_left(ev_crop_left),
        .frame_crop_right(ev_crop_right),
        .frame_has_ink(ev_has_ink),
        .frame_blocks(ev_blocks),
        .frame_box_left(ev_box_left),
        .frame_box_right(ev_box_right),
        .frame_box_valid(ev_box_valid),
        .frame_last(ev_last),
        .error_valid(ev_error),
        .error_code(ev_error_code),
        .error_col(ev_error_col),
        .error_row(ev_error_row),
        .active(ev_active),
        .exhausted(ev_exhausted),
        .frame_take_q(evidence_take_q)
    );

    // 重扫时把会话内的相对行号还原为原页绝对行号，便于按段回查
    wire [YW:0] abs_row_full = {1'b0, ev_row} +
        (rescan_mode ? {1'b0, rescan_lo} : {YW+1{1'b0}});
    wire [YW-1:0] abs_row = abs_row_full[YW-1:0];

    // ---- 每路记账：帧序号、交付/丢弃计数、必须重扫的丢弃行区间 ----
    reg [15:0] p_seq, p_delivered, p_dropped;
    reg [YW-1:0] p_drop_first, p_drop_last;
    reg p_overflow_latched, p_any_drop;
    reg [15:0] c_seq, c_delivered, c_dropped;
    reg [YW-1:0] c_drop_first, c_drop_last;
    reg c_overflow_latched, c_any_drop;
    reg p_rcpt_done, c_rcpt_done;   // 每路收据是否已独立入队

    // ---- FIFO ----
    wire p_push_ready, p_pop_valid, p_pop_take, p_fifo_rst, p_ser_rst;
    wire [PREV_W-1:0] p_push_data, p_pop_data;
    wire [PREV_AW:0] p_count, p_water;
    wire c_push_ready, c_pop_valid, c_pop_take, c_fifo_rst, c_ser_rst;
    wire [CROP_W-1:0] c_push_data, c_pop_data;
    wire [CROP_AW:0] c_count, c_water;

    assign p_fifo_rst = rst || prev_flush;
    assign c_fifo_rst = rst || crop_flush;
    assign p_ser_rst = rst || prev_flush;
    assign c_ser_rst = rst || crop_flush;

    // 帧处置：证据模块每帧保持两个周期，只在呈现的第一拍（take_q 尚为 0）处置一次。
    // 本路 FIFO 有空间则入队，否则该路显式丢弃；另一路完全不受影响。
    wire frame_first_cycle = ev_valid && !evidence_take_q;
    wire p_accept = frame_first_cycle && p_push_ready;
    wire p_drop_now = frame_first_cycle && !p_push_ready;
    wire c_accept = frame_first_cycle && c_push_ready;
    wire c_drop_now = frame_first_cycle && !c_push_ready;
    assign prev_overflow = p_drop_now;
    assign crop_overflow = c_drop_now;

    // ---- 预览帧打包（4 字） ----
    // 字0: [31:24]=0x10 类型 [23]=重扫 [22]=框有效 [21]保留 [20:16]=行(5) [15:0]=帧序号
    wire [31:0] p_w0 = {8'h10, rescan_mode, ev_box_valid, 1'b0,
                        abs_row[XW-1:0], p_seq};
    wire [31:0] p_w1 = {tag, 16'd0};
    // 字2: [31:16]块位图 [15:11]框左 [10:6]框右 [5:0]保留
    wire [31:0] p_w2 = {{(16-BLOCKS){1'b0}}, ev_blocks,
                        ev_box_left[XW-1:0], ev_box_right[XW-1:0], 6'd0};
    wire [31:0] p_w3 = 32'd0;
    wire [PREV_W-1:0] p_frame_payload = {p_w3, p_w2, p_w1, p_w0};

    // ---- 裁切帧打包（12 字） ----
    // 字0: [31:24]=0x11 [23]=本行有墨迹 [22]=重扫 [21]=框有效 [20:16]=行(5) [15:0]=帧序号
    wire [31:0] c_w0 = {8'h11, ev_has_ink, rescan_mode, ev_box_valid,
                        abs_row[XW-1:0], c_seq};
    wire [31:0] c_w1 = {tag, 16'd0};
    // 字2: [31:26]高分辨率有证裁切左 [25:20]裁切右 [19:14]低分辨框左 [13:8]框右 [7:0]保留
    // 裁切范围独立于低分辨框，框的舍入/缺失不会缩小它
    wire [31:0] c_w2 = {ev_crop_left, ev_crop_right,
                        {1'b0, ev_box_left[XW-1:0]},
                        {1'b0, ev_box_right[XW-1:0]}, 8'd0};
    wire [31:0] c_w3 = ev_ink;
    // 原始灰度按 4 列/字打包（低字节=最左列），直接从打包总线切片
    wire [31:0] c_w4  = ev_gray[31:0];
    wire [31:0] c_w5  = ev_gray[63:32];
    wire [31:0] c_w6  = ev_gray[95:64];
    wire [31:0] c_w7  = ev_gray[127:96];
    wire [31:0] c_w8  = ev_gray[159:128];
    wire [31:0] c_w9  = ev_gray[191:160];
    wire [31:0] c_w10 = ev_gray[223:192];
    wire [31:0] c_w11 = ev_gray[255:224];
    wire [CROP_W-1:0] c_frame_payload =
        {c_w11, c_w10, c_w9, c_w8, c_w7, c_w6, c_w5, c_w4, c_w3, c_w2, c_w1, c_w0};

    // ---- 页收据（4 字/路；收据不丢弃，END/FAULT 态等两路都有空间） ----
    // flags: [2]=本路有溢出/不完整 [1]=重扫 [0]=失败
    wire [7:0] p_flags = {5'd0, p_overflow_latched, rescan_mode, receipt_kind_failed};
    wire [7:0] c_flags = {5'd0, c_overflow_latched, rescan_mode, receipt_kind_failed};
    // 字0: [31:24]类型 [23:16]flags [15:0]帧序号
    wire [31:0] p_rcpt0 = {8'h20, p_flags, p_seq};
    wire [31:0] c_rcpt0 = {8'h21, c_flags, c_seq};
    wire [31:0] p_rcpt1 = {tag, 16'd0};
    wire [31:0] c_rcpt1 = {tag, 16'd0};
    // 字2: 高16位交付帧数，低16位丢弃帧数
    wire [31:0] p_rcpt2 = {p_delivered, p_dropped};
    wire [31:0] c_rcpt2 = {c_delivered, c_dropped};
    // 字3: [31:26]必须重扫首行 [25:20]必须重扫末行 [19:16]失败码 [15:8]错误列 [7:0]保留
    wire [31:0] p_rcpt3 =
        ({26'd0, p_any_drop ? p_drop_first : 6'd0} << 26) |
        ({26'd0, p_any_drop ? p_drop_last  : 6'd0} << 20) |
        ({28'd0, fault_code} << 16) |
        ({24'd0, receipt_kind_failed ? {3'b0, ev_error_col} : 8'd0} << 8);
    wire [31:0] c_rcpt3 =
        ({26'd0, c_any_drop ? c_drop_first : 6'd0} << 26) |
        ({26'd0, c_any_drop ? c_drop_last  : 6'd0} << 20) |
        ({28'd0, fault_code} << 16) |
        ({24'd0, receipt_kind_failed ? {3'b0, ev_error_col} : 8'd0} << 8);
    wire [PREV_W-1:0] p_receipt = {p_rcpt3, p_rcpt2, p_rcpt1, p_rcpt0};
    wire [CROP_W-1:0] c_receipt = {96'd0, c_rcpt3, c_rcpt2, c_rcpt1, c_rcpt0};

    // 每路收据独立入队：本路 FIFO 有空间即推，互不等待（一路暂停不阻塞另一路收据）
    wire p_rcpt_fire = (state == S_END || state == S_FAULT) &&
                       !p_rcpt_done && p_push_ready;
    wire c_rcpt_fire = (state == S_END || state == S_FAULT) &&
                       !c_rcpt_done && c_push_ready;
    // FIFO 入队选择：RUN 推帧；END/FAULT 各推各的收据（等本路空间，不丢弃、不互锁）
    wire p_push = (state == S_RUN) ? p_accept : p_rcpt_fire;
    wire c_push = (state == S_RUN) ? c_accept : c_rcpt_fire;
    assign p_push_data = (state == S_RUN) ? p_frame_payload : p_receipt;
    assign c_push_data = (state == S_RUN) ? c_frame_payload : c_receipt;

    record_fifo #(.WIDTH(PREV_W), .DEPTH(PREV_FIFO_DEPTH), .AW(PREV_AW)) prev_fifo (
        .clk(clk), .rst(p_fifo_rst),
        .push(p_push), .push_ready(p_push_ready), .push_data(p_push_data),
        .pop_valid(p_pop_valid), .pop(p_pop_take), .pop_data(p_pop_data),
        .count(p_count), .high_water(p_water)
    );
    record_fifo #(.WIDTH(CROP_W), .DEPTH(CROP_FIFO_DEPTH), .AW(CROP_AW)) crop_fifo (
        .clk(clk), .rst(c_fifo_rst),
        .push(c_push), .push_ready(c_push_ready), .push_data(c_push_data),
        .pop_valid(c_pop_valid), .pop(c_pop_take), .pop_data(c_pop_data),
        .count(c_count), .high_water(c_water)
    );

    record_serializer #(.WIDTH(PREV_W), .WORDS(PREV_W/32)) prev_ser (
        .clk(clk), .rst(p_ser_rst),
        .record_valid(p_pop_valid), .record_take(p_pop_take), .record_data(p_pop_data),
        .out_valid(prev_valid), .out_ready(prev_ready),
        .out_data(prev_data), .out_first(prev_first), .out_last(prev_last)
    );
    record_serializer #(.WIDTH(CROP_W), .WORDS(CROP_W/32)) crop_ser (
        .clk(clk), .rst(c_ser_rst),
        .record_valid(c_pop_valid), .record_take(c_pop_take), .record_data(c_pop_data),
        .out_valid(crop_valid), .out_ready(crop_ready),
        .out_data(crop_data), .out_first(crop_first), .out_last(crop_last)
    );

    // ---- 主控制与每路独立记账 ----
    always @(posedge clk) begin
        if (rst) begin
            state <= S_IDLE;
            prev_active <= 0;
            tag <= 0; width <= 0; height <= 0; threshold <= 0;
            rescan_mode <= 0; rescan_lo <= 0; rescan_hi <= 0;
            last_tag <= 0; last_width <= 0; last_height <= 0; last_threshold <= 128;
            last_first <= 0; last_last <= 0; last_rescan <= 0;
            rejected <= 0; rescan_ack <= 0;
            fault_code <= 0; receipt_kind_failed <= 0;
            p_seq <= 0; p_delivered <= 0; p_dropped <= 0;
            p_drop_first <= 0; p_drop_last <= 0;
            p_overflow_latched <= 0; p_any_drop <= 0;
            c_seq <= 0; c_delivered <= 0; c_dropped <= 0;
            c_drop_first <= 0; c_drop_last <= 0;
            c_overflow_latched <= 0; c_any_drop <= 0;
            p_rcpt_done <= 0; c_rcpt_done <= 0;
        end else begin
            rejected <= 0;
            rescan_ack <= 0;

            // 独立软复位：只清该路排队与本路记账，另一路保持完整可回查
            if (prev_flush) begin
                p_seq <= 0; p_delivered <= 0; p_dropped <= 0;
                p_drop_first <= 0; p_drop_last <= 0;
                p_overflow_latched <= 0; p_any_drop <= 0;
                p_rcpt_done <= 0;
            end
            if (crop_flush) begin
                c_seq <= 0; c_delivered <= 0; c_dropped <= 0;
                c_drop_first <= 0; c_drop_last <= 0;
                c_overflow_latched <= 0; c_any_drop <= 0;
                c_rcpt_done <= 0;
            end

            // 证据模块会话结束（最后一行 HOLD 收尾）时进入收据态
            prev_active <= ev_active;
            case (state)
                S_IDLE: begin
                    if (rescan_legal) begin
                        rescan_ack <= 1;
                        tag <= last_tag;
                        width <= last_width;
                        height <= {1'b0, rescan_last} - {1'b0, rescan_first} + 1'b1;
                        threshold <= last_threshold;
                        rescan_mode <= 1;
                        rescan_lo <= rescan_first;
                        rescan_hi <= rescan_last;
                        receipt_kind_failed <= 0;
                        p_rcpt_done <= 0; c_rcpt_done <= 0;
                        p_seq <= 0; p_delivered <= 0; p_dropped <= 0;
                        p_drop_first <= 0; p_drop_last <= 0;
                        p_overflow_latched <= 0; p_any_drop <= 0;
                        c_seq <= 0; c_delivered <= 0; c_dropped <= 0;
                        c_drop_first <= 0; c_drop_last <= 0;
                        c_overflow_latched <= 0; c_any_drop <= 0;
                        state <= S_RUN;
                    end else if (page_request && page_ready) begin
                        if (!legal || page_abort) begin
                            rejected <= 1;
                        end else begin
                            tag <= page_tag;
                            width <= page_width;
                            height <= page_height;
                            threshold <= page_threshold;
                            rescan_mode <= 0;
                            rescan_lo <= 0;
                            rescan_hi <= page_height[YW-1:0] - 1'b1;
                            receipt_kind_failed <= 0;
                            p_rcpt_done <= 0; c_rcpt_done <= 0;
                            p_seq <= 0; p_delivered <= 0; p_dropped <= 0;
                            p_drop_first <= 0; p_drop_last <= 0;
                            p_overflow_latched <= 0; p_any_drop <= 0;
                            c_seq <= 0; c_delivered <= 0; c_dropped <= 0;
                            c_drop_first <= 0; c_drop_last <= 0;
                            c_overflow_latched <= 0; c_any_drop <= 0;
                            state <= S_RUN;
                        end
                    end
                end

                S_RUN: begin
                    if (page_abort) begin
                        receipt_kind_failed <= 1;
                        fault_code <= 4'd3;
                        state <= S_FAULT;
                    end else if (ev_error) begin
                        receipt_kind_failed <= 1;
                        fault_code <= ev_error_code;
                        state <= S_FAULT;
                    end else begin
                        if (ev_valid) begin
                            // 预览路处置（独立于裁切路）
                            if (p_accept) begin
                                p_seq <= p_seq + 1'b1;
                                p_delivered <= p_delivered + 1'b1;
                            end else if (p_drop_now) begin
                                p_seq <= p_seq + 1'b1;
                                p_dropped <= p_dropped + 1'b1;
                                p_overflow_latched <= 1;
                                if (!p_any_drop)
                                    p_drop_first <= abs_row;
                                p_drop_last <= abs_row;
                                p_any_drop <= 1;
                            end
                            // 裁切路处置（独立于预览路）
                            if (c_accept) begin
                                c_seq <= c_seq + 1'b1;
                                c_delivered <= c_delivered + 1'b1;
                            end else if (c_drop_now) begin
                                c_seq <= c_seq + 1'b1;
                                c_dropped <= c_dropped + 1'b1;
                                c_overflow_latched <= 1;
                                if (!c_any_drop)
                                    c_drop_first <= abs_row;
                                c_drop_last <= abs_row;
                                c_any_drop <= 1;
                            end
                            // 最后一帧处置完毕即进入收据态（证据模块自行收尾）
                            if (ev_last) begin
                                state <= S_END;
                                last_tag <= tag;
                                last_width <= width;
                                last_height <= height;
                                last_threshold <= threshold;
                                last_first <= rescan_lo;
                                last_last <= rescan_hi;
                                last_rescan <= rescan_mode;
                            end
                        end
                    end
                end

                S_END: begin
                    if (p_rcpt_fire) p_rcpt_done <= 1;
                    if (c_rcpt_fire) c_rcpt_done <= 1;
                    // 两路收据各自独立入队；都完成（或某路被 flush 视为放弃）后才结束会话
                    if ((p_rcpt_done || p_rcpt_fire || prev_flush) &&
                        (c_rcpt_done || c_rcpt_fire || crop_flush))
                        state <= S_IDLE;
                end

                S_FAULT: begin
                    if (p_rcpt_fire) p_rcpt_done <= 1;
                    if (c_rcpt_fire) c_rcpt_done <= 1;
                    if ((p_rcpt_done || p_rcpt_fire || prev_flush) &&
                        (c_rcpt_done || c_rcpt_fire || crop_flush))
                        state <= S_IDLE;
                end

                default: state <= S_IDLE;
            endcase
        end
    end

    // ---- 诊断寄存器 ----
    always @* begin
        case (status_addr)
            5'd0: status_data = {tag, 16'd0};
            5'd1: status_data = {15'd0, rescan_mode, 8'd0,
                                  2'b0, state, page_busy, page_ready};
            5'd2: status_data = {p_delivered, p_dropped};
            5'd3: status_data = {c_delivered, c_dropped};
            5'd4: status_data = {p_seq, c_seq};
            5'd5: status_data = {2'b0, p_any_drop ? p_drop_first : 6'd0,
                                  2'b0, p_any_drop ? p_drop_last  : 6'd0,
                                  2'b0, c_any_drop ? c_drop_first : 6'd0,
                                  2'b0, c_any_drop ? c_drop_last  : 6'd0};
            5'd6: status_data = {7'd0, p_count, 3'd0, p_water,
                                  7'd0, c_count, 3'd0, c_water};
            5'd7: status_data = {30'd0, crop_overflow, prev_overflow};
            5'd8: status_data = {16'd0, last_tag};
            5'd9: status_data = {2'b0, last_first, 2'b0, last_last,
                                  7'd0, last_rescan, receipt_kind_failed};
            default: status_data = 32'd0;
        endcase
    end
endmodule
