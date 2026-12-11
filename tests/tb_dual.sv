
`timescale 1ns/1ps
// 双路行读扫描器验证：
//  A. 同宽度细笔画：低分辨率框可舍入/缺失，但高分辨率有证裁切必须完整覆盖且可回查灰度；
//  B. 两路独立暂停：一路停顿/到达有界存储上限不阻塞另一路，收据标明谁完整、哪段必须重扫；
//  C. 重扫对账：重扫帧带原页号、重扫标志与绝对行号；
//  D. 暂停与（软）复位后帧标记、页收据仍可重新核对；
//  E. 暂停期稳定、非法请求拒绝、主动取消、帧标记错误。
module tb_dual;
    reg clk = 0;
    always #5 clk = ~clk;
    reg rst = 1;

    reg page_request = 0, page_abort = 0;
    wire page_ready, page_busy, page_rejected;
    reg [15:0] page_tag = 0;
    reg [5:0] page_width = 0;
    reg [6:0] page_height = 0;
    reg [7:0] page_threshold = 100;
    reg rescan_request = 0;
    reg [5:0] rescan_first = 0, rescan_last = 0;
    wire rescan_accepted;
    reg sample_valid = 0;
    wire sample_ready;
    reg [7:0] sample_gray = 0;
    reg sample_end_line = 0, sample_end_page = 0;

    wire prev_valid, prev_first, prev_last, crop_valid, crop_first, crop_last;
    reg prev_ready = 1, crop_ready = 1;
    wire [31:0] prev_data, crop_data;
    reg prev_flush = 0, crop_flush = 0;
    wire prev_overflow, crop_overflow;
    reg [4:0] status_addr = 0;
    wire [31:0] status_data;

    dual_scanner dut (
        .clk(clk), .rst(rst),
        .page_request(page_request), .page_ready(page_ready), .page_tag(page_tag),
        .page_width(page_width), .page_height(page_height),
        .page_threshold(page_threshold), .page_abort(page_abort),
        .page_busy(page_busy), .page_rejected(page_rejected),
        .rescan_request(rescan_request), .rescan_first(rescan_first),
        .rescan_last(rescan_last), .rescan_accepted(rescan_accepted),
        .sample_valid(sample_valid), .sample_ready(sample_ready),
        .sample_gray(sample_gray), .sample_end_line(sample_end_line),
        .sample_end_page(sample_end_page),
        .prev_valid(prev_valid), .prev_ready(prev_ready), .prev_data(prev_data),
        .prev_first(prev_first), .prev_last(prev_last), .prev_flush(prev_flush),
        .crop_valid(crop_valid), .crop_ready(crop_ready), .crop_data(crop_data),
        .crop_first(crop_first), .crop_last(crop_last), .crop_flush(crop_flush),
        .prev_overflow(prev_overflow), .crop_overflow(crop_overflow),
        .status_addr(status_addr), .status_data(status_data)
    );

    // ---- 两路独立监视：各自收各自的字，暂停时检查稳定（阻塞记分板，避免索引错位） ----
    integer pn = 0, cn = 0;
    reg [31:0] prev_pkt [0:511];
    reg [31:0] crop_pkt [0:511];
    integer pw = 0, cw = 0;
    reg [31:0] p_hold_data, c_hold_data;
    reg p_hold_first, p_hold_last, c_hold_first, c_hold_last;
    reg p_was_stall = 0, c_was_stall = 0;

    always @(posedge clk) begin
        if (rst) begin
            pn = 0; cn = 0; pw = 0; cw = 0;
            p_was_stall = 0; c_was_stall = 0;
        end else begin
            if (prev_valid && !prev_ready) begin
                if (p_was_stall) begin
                    if (prev_data !== p_hold_data || prev_first !== p_hold_first ||
                        prev_last !== p_hold_last)
                        $fatal(1, "preview stream changed while paused");
                end
                p_was_stall = 1;
                p_hold_data = prev_data; p_hold_first = prev_first; p_hold_last = prev_last;
            end else
                p_was_stall = 0;
            if (prev_valid && prev_ready) begin
                if (prev_first !== (pw == 0) || prev_last !== (pw == 3))
                    $fatal(1, "preview first/last marker wrong at packet %0d word %0d", pn, pw);
                prev_pkt[pn*4+pw] = prev_data;
                if (pw == 3) begin pw = 0; pn = pn + 1; end
                else pw = pw + 1;
            end

            if (crop_valid && !crop_ready) begin
                if (c_was_stall) begin
                    if (crop_data !== c_hold_data || crop_first !== c_hold_first ||
                        crop_last !== c_hold_last)
                        $fatal(1, "crop stream changed while paused");
                end
                c_was_stall = 1;
                c_hold_data = crop_data; c_hold_first = crop_first; c_hold_last = crop_last;
            end else
                c_was_stall = 0;
            if (crop_valid && crop_ready) begin
                if (crop_first !== (cw == 0) || crop_last !== (cw == 11))
                    $fatal(1, "crop first/last marker wrong at packet %0d word %0d", cn, cw);
                crop_pkt[cn*12+cw] = crop_data;
                if (cw == 11) begin cw = 0; cn = cn + 1; end
                else cw = cw + 1;
            end
        end
    end

    task tick; begin @(posedge clk); #1; end endtask

    // 每个测试页前清零两路记分板（监视进程在时钟沿外更新，任务内可安全重置）
    task reset_counts;
    begin
        pn = 0; cn = 0; pw = 0; cw = 0;
    end endtask

    task open_page(input [15:0] id, input [5:0] w, input [6:0] h, input [7:0] th);
    begin
        @(negedge clk);
        page_tag = id; page_width = w; page_height = h; page_threshold = th;
        page_request = 1;
        while (!page_ready) tick();
        tick();
        if (page_rejected) $fatal(1, "page %0d unexpectedly rejected", id);
        @(negedge clk); page_request = 0;
        while (!sample_ready && page_busy) tick();
    end endtask

    task feed_pixel(input [7:0] g, input le, input pe);
    integer tries;
    begin
        @(negedge clk);
        sample_valid = 1; sample_gray = g;
        sample_end_line = le; sample_end_page = pe;
        tries = 0;
        while (!sample_ready && tries < 10000) begin
            @(negedge clk); tries = tries + 1;
        end
        if (tries >= 10000) $fatal(1, "input stalled");
        tick();
        @(negedge clk); sample_valid = 0;
        sample_end_line = 0; sample_end_page = 0;
    end endtask

    // bits[x]=1 表示墨迹（暗值 20），否则背景（亮值 230）
    task feed_row(input [31:0] bits, input integer w, input last);
    integer x;
    begin
        for (x = 0; x < w; x = x + 1)
            feed_pixel(bits[x] ? 8'd20 : 8'd230, x == w-1, last && x == w-1);
    end endtask

    task wait_idle(input integer timeout);
    integer t;
    begin
        t = 0;
        while (page_busy && t < timeout) begin tick(); t = t + 1; end
        if (t >= timeout) $fatal(1, "wait_idle timeout");
    end endtask

    // 可靠排空：mode 0=两路，1=只等裁切路，2=只等预览路
    task drain_masked(input integer mode);
    integer t, quiet;
    begin
        t = 0; quiet = 0;
        while (t < 20000 && quiet < 5) begin
            tick(); t = t + 1;
            if (mode == 1 ?
                    (dut.c_count == 0 && !dut.crop_ser.active) :
                mode == 2 ?
                    (dut.p_count == 0 && !dut.prev_ser.active) :
                    (dut.p_count == 0 && dut.c_count == 0 &&
                     !dut.prev_ser.active && !dut.crop_ser.active))
                quiet = quiet + 1;
            else
                quiet = 0;
        end
        if (t >= 20000) $fatal(1, "drain timeout");
    end endtask

    task drain; begin drain_masked(0); end endtask

    function [7:0] crop_gray(input integer idx, input integer x);
        // 记录 idx 的灰度从字 4 开始，每字 4 字节（小端：低字节为最左列）
        reg [31:0] wordv;
        begin
            wordv = crop_pkt[idx*12 + 4 + (x/4)];
            case (x % 4)
                0: crop_gray = wordv[7:0];
                1: crop_gray = wordv[15:8];
                2: crop_gray = wordv[23:16];
                default: crop_gray = wordv[31:24];
            endcase
        end
    endfunction

    // ---- A. 同宽度细笔画：低分辨框缺失/舍入不得缩小高分辨率裁切 ----
    task test_thin_stroke;
    integer i;
    reg [31:0] w0;
    begin
        reset_counts;
        prev_ready = 1; crop_ready = 1;
        open_page(16'hA0, 8, 3, 100);
        // 行0：细竖笔画在列1，主笔画在列4,5（同宽 8 列）
        feed_row(32'h00000032, 8, 0); // bits 1,4,5
        // 行1：仅列1 的细笔画（低分辨率块0 仍应被点亮，这里验证框仍可能更窄）
        feed_row(32'h00000002, 8, 0); // bit 1
        // 行2：列0,1 细笔画 + 列5
        feed_row(32'h00000023, 8, 1); // bits 0,1,5
        wait_idle(5000);
        drain();
        if (pn != 4 || cn != 4)
            $fatal(1, "thin stroke record count p=%0d c=%0d want 4 each", pn, cn);

        // 每个高分辨率裁切帧都必须覆盖该行全部墨迹列（含低分辨可能漏掉的细笔画）
        for (i = 0; i < 3; i = i + 1) begin
            w0 = crop_pkt[i*12];
            if (w0[31:24] != 8'h11) $fatal(1, "crop frame type wrong");
            if (w0[23] != 1'b1) $fatal(1, "crop frame missing ink flag row %0d", i);
            // 字2：[31:26] crop_left, [25:20] crop_right
            if (crop_pkt[i*12+2][31:26] != 6'd1 && i != 2)
                $fatal(1, "row %0d crop_left must reach thin stroke col1 got %0d",
                       i, crop_pkt[i*12+2][31:26]);
        end
        // 行0/1 裁切范围 1..5 / 1..1
        if (crop_pkt[0*12+2][31:26] != 6'd1 || crop_pkt[0*12+2][25:20] != 6'd5)
            $fatal(1, "row0 crop window shrunk: %0d..%0d",
                   crop_pkt[2][31:26], crop_pkt[2][25:20]);
        if (crop_pkt[1*12+2][31:26] != 6'd1 || crop_pkt[1*12+2][25:20] != 6'd1)
            $fatal(1, "row1 thin stroke must give crop 1..1");
        if (crop_pkt[2*12+2][31:26] != 6'd0 || crop_pkt[2*12+2][25:20] != 6'd5)
            $fatal(1, "row2 crop must span 0..5 got %0d..%0d",
                   crop_pkt[2*12+2][31:26], crop_pkt[2*12+2][25:20]);

        // 低分辨率框按 2 列块舍入：只含列1 的块框为 0..1，无法表达单列；框比裁切宽/不同都可接受，
        // 关键是裁切没有被框缩小。行0 块0 与块2 点亮 -> 框 0..5
        if (prev_pkt[0][22] != 1'b1) $fatal(1, "preview box should be valid row0");
        // 字2: [31:16]块位图 [15:11]框左 [10:6]框右
        if (prev_pkt[0*4+2][15:11] != 5'd0 || prev_pkt[0*4+2][10:6] != 5'd5)
            $fatal(1, "preview row0 block box want 0..5");
        if (prev_pkt[1*4+2][15:11] != 5'd0 || prev_pkt[1*4+2][10:6] != 5'd1)
            $fatal(1, "preview row1 block box rounded to 0..1, crop keeps exact 1");

        // 可回查：裁切帧字3 墨迹位图与字4..11 原始灰度逐列一致
        if (crop_pkt[0*12+3][1] !== 1'b1 || crop_pkt[0*12+3][5] !== 1'b1)
            $fatal(1, "crop ink bitmap lost thin stroke");
        if (crop_gray(0, 1) != 8'd20 || crop_gray(0, 4) != 8'd20 ||
            crop_gray(0, 2) != 8'd230)
            $fatal(1, "crop grayscale not traceable: %0d %0d %0d",
                   crop_gray(0,1), crop_gray(0,4), crop_gray(0,2));
        if (crop_gray(1, 1) != 8'd20)
            $fatal(1, "thin stroke row grayscale missing from crop record");

        // 帧序号两路各自单调，且同帧行号一致
        for (i = 0; i < 3; i = i + 1) begin
            if (prev_pkt[i*4][15:0] != i[15:0] || crop_pkt[i*12][15:0] != i[15:0])
                $fatal(1, "frame sequence not monotonic at row %0d", i);
            if (prev_pkt[i*4][20:16] != i[5:0] || crop_pkt[i*12][20:16] != i[5:0])
                $fatal(1, "row tag mismatch at frame %0d", i);
        end

        // 收据（每路最后一条）
        if (prev_pkt[3*4][31:24] != 8'h20 || crop_pkt[3*12][31:24] != 8'h21)
            $fatal(1, "receipt type missing");
        if (prev_pkt[3*4+2] != 32'h00030000 || crop_pkt[3*12+2] != 32'h00030000)
            $fatal(1, "both channels must report 3 delivered 0 dropped, got p=%h c=%h",
                   prev_pkt[14], crop_pkt[38]);
        $display("PASS A thin-stroke: preview rounding never shrinks evidence crop, grayscale traceable");
    end endtask

    // ---- B. 独立暂停 + 有界存储上限：谁完整、哪段重扫 ----
    task test_independent_pause_overflow;
    integer r;
    begin
        reset_counts;
        // 暂停预览路，裁切路保持接收
        prev_ready = 0; crop_ready = 1;
        open_page(16'hB0, 4, 8, 100);
        for (r = 0; r < 8; r = r + 1)
            feed_row(32'h00000001, 4, r == 7); // 每行列0 墨迹
        // 等待扫描结束（证据采集不被下游停顿阻塞）
        repeat(40) tick();
        // 裁切路全程不阻塞：8 帧 + 1 收据全部交付（预览路暂停不影响它）
        drain_masked(1);
        if (cn != 9)
            $fatal(1, "crop channel must stay complete during preview pause, cn=%0d", cn);
        // 有界缓存 = FIFO 深度4 + 串行器保持1 = 5 条。8 帧中 3 帧在存储上限处被显式丢弃，
        // 5 条留存逐字交付；收据再 1 条，共 6 包。
        prev_ready = 1;
        wait_idle(8000);
        drain();
        if (pn != 6) // 5 留存帧 + 1 收据
            $fatal(1, "preview bounded storage: want 6 packets (5 frames+receipt), got %0d", pn);

        // 预览收据：5 帧成功进入有界存储并交付，3 帧到上限显式丢弃，重扫段=行5..7
        if (prev_pkt[(pn-1)*4][31:24] != 8'h20)
            $fatal(1, "preview receipt missing after overflow");
        if (prev_pkt[(pn-1)*4+2] != 32'h00050003)
            $fatal(1, "preview receipt counts want delivered=5 dropped=3 got %h",
                   prev_pkt[(pn-1)*4+2]);
        if (prev_pkt[(pn-1)*4][18] != 1'b1)
            $fatal(1, "preview receipt must flag overflow/incomplete");
        // 字3：[31:26] 重扫首行 [25:20] 重扫末行
        if (prev_pkt[(pn-1)*4+3][31:26] != 6'd5)
            $fatal(1, "rescan first segment want row 5");
        if (prev_pkt[(pn-1)*4+3][25:20] != 6'd7)
            $fatal(1, "rescan last segment want row 7");

        // 裁切收据：完整（丢弃0、溢出标志0）
        if (crop_pkt[(cn-1)*12][31:24] != 8'h21)
            $fatal(1, "crop receipt missing");
        if (crop_pkt[(cn-1)*12+2] != 32'h00080000)
            $fatal(1, "crop receipt must show 8 delivered 0 dropped got %h",
                   crop_pkt[(cn-1)*12+2]);
        if (crop_pkt[(cn-1)*12][18] != 1'b0)
            $fatal(1, "crop channel wrongly marked overflow");

        // 留存的预览帧序号仍单调、与裁切帧同号可对照（帧序号不因丢弃而重复）
        if (prev_pkt[0][15:0] != 16'd0)
            $fatal(1, "first retained preview frame must keep seq 0");

        // 状态寄存器：预览路交付/丢弃计数
        status_addr = 2; #1;
        if (status_data != 32'h00050003)
            $fatal(1, "status preview delivered/dropped wrong %h", status_data);
        status_addr = 3; #1;
        if (status_data != 32'h00080000)
            $fatal(1, "status crop delivered/dropped wrong %h", status_data);
        $display("PASS B independent pause: crop complete, preview bounded drop + rescan segment reported");
    end endtask

    // ---- C. 重扫对账 ----
    task test_rescan;
    integer i, base;
    begin
        reset_counts;
        prev_ready = 1; crop_ready = 1;
        open_page(16'hC0, 8, 4, 100);
        feed_row(32'h00000003, 8, 0);
        feed_row(32'h0000000c, 8, 0);
        feed_row(32'h00000030, 8, 0);
        feed_row(32'h000000c0, 8, 1);
        wait_idle(5000); drain();

        // 请求重扫原页行 1..2
        @(negedge clk);
        rescan_request = 1; rescan_first = 6'd1; rescan_last = 6'd2;
        tick();
        if (!rescan_accepted) $fatal(1, "rescan request not accepted when idle");
        @(negedge clk); rescan_request = 0;
        // 重扫会话高度=2 行，宽度沿用原页 8
        feed_row(32'h0000000c, 8, 0); // 原行1
        feed_row(32'h00000030, 8, 1); // 原行2
        wait_idle(5000); drain();

        // 首页 4帧+1收据=5；重扫 2帧+1收据=3；每路共 8 条
        if (pn != 8 || cn != 8)
            $fatal(1, "rescan record totals wrong p=%0d c=%0d", pn, cn);
        base = 5; // 重扫第一帧在数组的下标（前一页 4帧+1收据）
        for (i = 0; i < 2; i = i + 1) begin
            // 预览重扫标志在 bit23，裁切在 bit22；原页号、绝对行号 1,2
            if (prev_pkt[(base+i)*4][23] != 1'b1)
                $fatal(1, "rescan preview frame flag missing");
            if (prev_pkt[(base+i)*4+1][31:16] != 16'hC0)
                $fatal(1, "rescan frame lost original page tag");
            if (prev_pkt[(base+i)*4][20:16] != (i+1))
                $fatal(1, "rescan absolute row want %0d got %0d",
                       i+1, prev_pkt[(base+i)*4][20:16]);
            if (crop_pkt[(base+i)*12][22] != 1'b1 ||
                crop_pkt[(base+i)*12][20:16] != (i+1))
                $fatal(1, "rescan crop frame flag/row wrong");
            // 重扫灰度仍可回查
            if (i == 0 && crop_gray(base+i, 2) != 8'd20)
                $fatal(1, "rescanned grayscale not traceable");
        end
        // 重扫收据（rcpt0 重扫标志在 bit17）带重扫标志且无丢弃
        if (prev_pkt[(base+2)*4][31:24] != 8'h20 ||
            prev_pkt[(base+2)*4][17] != 1'b1)
            $fatal(1, "rescan receipt flag missing");
        if (prev_pkt[(base+2)*4+2] != 32'h00020000)
            $fatal(1, "rescan receipt counts wrong");
        $display("PASS C rescan: original tag, rescan flag, absolute rows and grayscale reconcile");
    end endtask

    // ---- D. 软复位一路不影响另一路；复位后帧标记重新从 0 可核对 ----
    task test_flush_independence;
    integer before_c;
    begin
        reset_counts;
        prev_ready = 1; crop_ready = 0; // 裁切路暂停，先在其 FIFO 积帧
        open_page(16'hD0, 4, 2, 100);
        feed_row(32'h00000005, 4, 0);
        feed_row(32'h0000000a, 4, 1);
        repeat(30) tick();
        // 预览路不受裁切暂停影响，独立排空（2帧+收据）
        drain_masked(2);
        before_c = cn;
        if (pn != 3) $fatal(1, "preview should fully deliver before flush test, pn=%0d", pn);

        // 只软复位预览路：裁切路留存内容必须原样保留
        @(negedge clk); prev_flush = 1; tick(); @(negedge clk); prev_flush = 0;
        crop_ready = 1;
        wait_idle(5000);
        drain();
        // 裁切路 2 帧 + 1 收据在恢复后完整交付
        if (cn - before_c != 3)
            $fatal(1, "crop channel must survive preview flush, delta=%0d", cn-before_c);

        // 复位后新页：预览帧序号重新从 0 开始，且与收据仍可逐帧核对
        open_page(16'hD1, 4, 1, 100);
        feed_row(32'h00000001, 4, 1);
        wait_idle(5000); drain();
        if (prev_pkt[(pn-2)*4][15:0] != 16'd0)
            $fatal(1, "frame marker must restart at 0 after flush");
        if (prev_pkt[(pn-1)*4][31:24] != 8'h20)
            $fatal(1, "receipt missing after flush");
        $display("PASS D flush: one channel reset, other retained; markers re-checkable after reset");
    end endtask

    // ---- E. 暂停稳定性已由监视进程覆盖；这里测非法请求、取消、帧标记错误 ----
    task test_misc;
    begin
        reset_counts;
        prev_ready = 1; crop_ready = 1;
        // 非法页宽
        @(negedge clk);
        page_tag = 16'hE0; page_width = 0; page_height = 2; page_threshold = 100;
        page_request = 1; tick();
        if (!page_rejected || page_busy) $fatal(1, "zero width must reject");
        @(negedge clk); page_request = 0; tick();
        if (page_rejected) $fatal(1, "reject must be a pulse");

        // 主动取消
        open_page(16'hE1, 4, 2, 100);
        feed_pixel(8'd20, 0, 0);
        @(negedge clk); page_abort = 1; tick(); @(negedge clk); page_abort = 0;
        wait_idle(2000); drain();
        if (prev_pkt[(pn-1)*4][31:24] != 8'h20 ||
            prev_pkt[(pn-1)*4][16] != 1'b1)
            $fatal(1, "abort must produce failed preview receipt");
        if (prev_pkt[(pn-1)*4+3][19:16] != 4'd3)
            $fatal(1, "abort failure code want 3");
        if (crop_pkt[(cn-1)*12][16] != 1'b1)
            $fatal(1, "abort must produce failed crop receipt");

        // 帧标记错误（行尾标记提前）-> 失败码1，两路失败收据
        open_page(16'hE2, 4, 2, 100);
        feed_pixel(8'd20, 1, 0); // 第一像素就报行尾，与 width=4 不符
        wait_idle(2000); drain();
        if (prev_pkt[(pn-1)*4][31:24] != 8'h20 ||
            prev_pkt[(pn-1)*4][16] != 1'b1 ||
            prev_pkt[(pn-1)*4+3][19:16] != 4'd1)
            $fatal(1, "marker error code 1 not reported on preview");
        if (crop_pkt[(cn-1)*12][31:24] != 8'h21 ||
            crop_pkt[(cn-1)*12+3][19:16] != 4'd1)
            $fatal(1, "marker error code 1 not reported on crop");
        $display("PASS E misc: reject pulse, abort code 3, marker fault code 1 on both channels");
    end endtask

    // ---- F. 低分辨率框缺失（空白行）不得产生伪裁切；细笔画行裁切仍精确 ----
    task test_missing_box;
    begin
        reset_counts;
        prev_ready = 1; crop_ready = 1;
        open_page(16'hF0, 8, 2, 100);
        feed_row(32'h00000000, 8, 0);            // 行0 全背景：框无效、无墨迹
        feed_row(32'h00000002, 8, 1);            // 行1 仅列1 细笔画
        wait_idle(5000); drain();
        if (pn != 3 || cn != 3)
            $fatal(1, "missing-box record count wrong p=%0d c=%0d", pn, cn);

        // 空白行：预览框无效，裁切帧 has_ink=0（不存在有证范围，不伪造裁切）
        if (prev_pkt[0][22] != 1'b0)
            $fatal(1, "blank row preview box must be invalid");
        if (crop_pkt[0][23] != 1'b0)
            $fatal(1, "blank row crop must report no ink");

        // 细笔画行：即使低分辨率只能给块舍入框 0..1，高分辨率裁切精确为 1..1
        if (prev_pkt[1*4][22] != 1'b1)
            $fatal(1, "ink row preview box should be valid");
        if (prev_pkt[1*4+2][15:11] != 5'd0 || prev_pkt[1*4+2][10:6] != 5'd1)
            $fatal(1, "ink row preview box rounded 0..1");
        if (crop_pkt[1*12][23] != 1'b1)
            $fatal(1, "ink row crop must report ink");
        if (crop_pkt[1*12+2][31:26] != 6'd1 || crop_pkt[1*12+2][25:20] != 6'd1)
            $fatal(1, "thin stroke crop must stay exact 1..1 despite rounded/missing box");
        // 灰度仍可回查
        if (crop_gray(1, 1) != 8'd20 || crop_gray(1, 0) != 8'd230)
            $fatal(1, "ink row grayscale not traceable");
        $display("PASS F missing-box: absent/rounded preview never fabricates or shrinks evidence crop");
    end endtask

    initial begin
        if ($test$plusargs("acceptance")) begin
            $dumpfile("build/dual_acceptance.vcd");
            $dumpvars(0, tb_dual);
        end
        repeat (3) tick();
        @(negedge clk); rst = 0;
        repeat (2) tick();
        test_thin_stroke();
        test_independent_pause_overflow();
        test_rescan();
        test_flush_independence();
        test_misc();
        test_missing_box();
        $display("PASS dual_scanner preview=%0d crop=%0d packets", pn, cn);
        $finish;
    end

    initial begin
        #2000000;
        $fatal(1, "global timeout");
    end
endmodule
