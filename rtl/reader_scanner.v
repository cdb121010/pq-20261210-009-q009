
module reader_scanner (
    input wire clk,
    input wire rst,
    input wire cfg_begin,
    input wire cfg_valid,
    input wire [4:0] cfg_col,
    input wire [7:0] cfg_dark,
    input wire [7:0] cfg_white,
    input wire cfg_commit,
    input wire cfg_discard,
    output wire cfg_open,
    output wire cfg_complete,
    output wire cfg_error,
    output wire cfg_committed,
    output wire [15:0] generation,
    input wire page_request,
    output wire page_ready,
    input wire [15:0] page_tag,
    input wire [5:0] page_width,
    input wire [6:0] page_height,
    input wire [7:0] page_threshold,
    input wire [5:0] page_min_ink,
    input wire [5:0] page_join_gap,
    input wire [6:0] page_band_gap,
    input wire page_abort,
    output wire page_busy,
    output wire page_rejected,
    input wire sample_valid,
    output wire sample_ready,
    input wire [7:0] sample_gray,
    input wire sample_end_line,
    input wire sample_end_page,
    output wire stream_valid,
    input wire stream_ready,
    output wire [31:0] stream_data,
    output wire stream_first,
    output wire stream_last,
    input wire [4:0] status_addr,
    output reg [31:0] status_data
);
    wire [4:0] cal_col;
    wire [7:0] dark, white;
    wire opened;
    wire cancel;
    wire collecting;
    wire [15:0] id;
    wire [15:0] page_generation;
    wire [5:0] width, min_ink, join_gap;
    wire [6:0] height, band_gap;
    wire [7:0] threshold;
    wire frame_failed;
    wire receipt_ready, receipt_valid;
    wire [3:0] failure_code;
    wire [4:0] failure_col;
    wire [5:0] failure_row;
    wire capture_error;
    wire [3:0] capture_error_code;
    wire [4:0] capture_error_col;
    wire [5:0] capture_error_row;
    wire capture_active, capture_exhausted, capture_ready;
    wire capture_valid, capture_row_ready;
    wire [31:0] capture_bits;
    wire [5:0] capture_row;
    wire [5:0] capture_low, capture_high;
    wire capture_last;
    wire segment_valid, segment_ready;
    wire [4:0] segment_left, segment_right;
    wire [5:0] segment_row, segment_ink;
    wire row_valid, row_mux_ready, row_band_ready, row_done;
    wire [5:0] row_num, row_ink, row_low, row_high, row_segments_count;
    wire row_last, segment_busy;
    wire band_valid, band_ready;
    wire [4:0] band_left, band_right;
    wire [5:0] band_first, band_last;
    wire [15:0] band_ink, band_segments;
    wire [6:0] band_lines;
    wire groups_finished;
    wire [15:0] pixels, ink, low_clip, high_clip, segments, bands;
    wire [6:0] rows, occupied_rows;
    wire [4:0] bbox_left, bbox_right;
    wire [5:0] bbox_first, bbox_last;
    wire bbox_valid;
    wire [7:0] quality;
    wire [191:0] record_payload, packet_payload;
    wire enqueue, enqueue_ready, dequeue, dequeue_valid;
    wire select_receipt;
    wire [2:0] queue_count, high_water;
    wire packet_idle;
    wire [31:0] packets_sent;
    wire [31:0] pages_ok, pages_failed, samples_received, samples_blocked, packets_blocked;
    wire [15:0] current_samples, current_segments, current_lines, current_bands;
    wire [15:0] last_samples, last_segments, last_lines, last_bands;
    wire last_failed;
    wire accepting = collecting && !page_abort && !capture_error && !cancel;
    wire sample_fire = sample_valid && sample_ready;
    wire segment_fire = segment_valid && segment_ready;
    wire row_fire = row_valid && row_mux_ready && row_band_ready;
    wire band_fire = band_valid && band_ready;
    wire receipt_fire = receipt_valid && receipt_ready;
    assign sample_ready = capture_ready && accepting;

    calibration table_store(
        .clk(clk),
        .rst(rst),
        .page_busy(page_busy),
        .begin_cfg(cfg_begin),
        .cfg_valid(cfg_valid),
        .cfg_col(cfg_col),
        .cfg_dark(cfg_dark),
        .cfg_white(cfg_white),
        .commit_cfg(cfg_commit),
        .discard_cfg(cfg_discard),
        .cfg_open(cfg_open),
        .cfg_error(cfg_error),
        .cfg_committed(cfg_committed),
        .cfg_complete(cfg_complete),
        .generation(generation),
        .sample_col(cal_col),
        .dark(dark),
        .white(white)
    );

    page_session session(
        .clk(clk),
        .rst(rst),
        .request(page_request),
        .request_ready(page_ready),
        .request_id(page_tag),
        .request_width(page_width),
        .request_height(page_height),
        .request_threshold(page_threshold),
        .request_min_ink(page_min_ink),
        .request_join_gap(page_join_gap),
        .request_band_gap(page_band_gap),
        .calibration_version(generation),
        .cfg_commit(cfg_commit),
        .requested_abort(page_abort),
        .capture_error(capture_error),
        .capture_error_code(capture_error_code),
        .capture_error_col(capture_error_col),
        .capture_error_row(capture_error_row),
        .all_bands_finished(groups_finished),
        .receipt_ready(receipt_ready),
        .opened(opened),
        .cancel(cancel),
        .page_busy(page_busy),
        .receipt_valid(receipt_valid),
        .receipt_failed(frame_failed),
        .rejected(page_rejected),
        .failure_code(failure_code),
        .failure_col(failure_col),
        .failure_row(failure_row),
        .page_id(id),
        .page_generation(page_generation),
        .width(width),
        .height(height),
        .threshold(threshold),
        .min_ink(min_ink),
        .join_gap(join_gap),
        .band_gap(band_gap),
        .collecting(collecting)
    );

    line_capture capture(
        .clk(clk),
        .rst(rst),
        .start(opened),
        .cancel(cancel),
        .width(width),
        .height(height),
        .threshold(threshold),
        .pixel_valid(sample_valid && accepting),
        .pixel_ready(capture_ready),
        .pixel(sample_gray),
        .pixel_line_end(sample_end_line),
        .pixel_page_end(sample_end_page),
        .cal_col(cal_col),
        .cal_dark(dark),
        .cal_white(white),
        .row_valid(capture_valid),
        .row_ready(capture_row_ready),
        .row_bits(capture_bits),
        .row_number(capture_row),
        .row_low_clip(capture_low),
        .row_high_clip(capture_high),
        .row_last(capture_last),
        .error_valid(capture_error),
        .error_code(capture_error_code),
        .error_col(capture_error_col),
        .error_row(capture_error_row),
        .active(capture_active),
        .exhausted(capture_exhausted)
    );

    row_segments words(
        .clk(clk),
        .rst(rst),
        .cancel(cancel),
        .width(width),
        .min_ink(min_ink),
        .join_gap(join_gap),
        .row_valid(capture_valid && accepting),
        .row_ready(capture_row_ready),
        .row_bits(capture_bits),
        .row_number(capture_row),
        .row_low_clip(capture_low),
        .row_high_clip(capture_high),
        .row_last(capture_last),
        .seg_valid(segment_valid),
        .seg_ready(segment_ready),
        .seg_left(segment_left),
        .seg_right(segment_right),
        .seg_row(segment_row),
        .seg_ink(segment_ink),
        .row_done_valid(row_valid),
        .row_done_ready(row_fire),
        .done_row(row_num),
        .done_ink(row_ink),
        .done_low_clip(row_low),
        .done_high_clip(row_high),
        .done_segments(row_segments_count),
        .done_last(row_last),
        .busy(segment_busy)
    );

    reading_band grouping(
        .clk(clk),
        .rst(rst),
        .page_start(opened),
        .cancel(cancel),
        .segment_valid(segment_fire),
        .segment_left(segment_left),
        .segment_right(segment_right),
        .segment_ink(segment_ink),
        .segment_row(segment_row),
        .line_valid(row_fire),
        .line_ready(row_band_ready),
        .line_number(row_num),
        .line_last(row_last),
        .gap_limit(band_gap),
        .band_valid(band_valid),
        .band_ready(band_ready),
        .band_left(band_left),
        .band_right(band_right),
        .band_first(band_first),
        .band_last(band_last),
        .band_ink(band_ink),
        .band_segments(band_segments),
        .band_lines(band_lines),
        .finished(groups_finished)
    );

    page_metrics measurements(
        .clk(clk),
        .rst(rst),
        .page_start(opened),
        .row_accepted(row_fire),
        .width(width),
        .row_ink(row_ink),
        .row_low_clip(row_low),
        .row_high_clip(row_high),
        .row_segments(row_segments_count),
        .band_accepted(band_fire),
        .band_left(band_left),
        .band_right(band_right),
        .band_first(band_first),
        .band_last(band_last),
        .pixels(pixels),
        .ink(ink),
        .low_clip(low_clip),
        .high_clip(high_clip),
        .segments(segments),
        .bands(bands),
        .rows(rows),
        .occupied_rows(occupied_rows),
        .bbox_valid(bbox_valid),
        .bbox_left(bbox_left),
        .bbox_right(bbox_right),
        .bbox_first(bbox_first),
        .bbox_last(bbox_last),
        .quality(quality)
    );

    record_mux records(
        .page_id(id),
        .generation(page_generation),
        .accepting(accepting),
        .push_ready(enqueue_ready),
        .push(enqueue),
        .payload(record_payload),
        .seg_valid(segment_valid),
        .seg_ready(segment_ready),
        .seg_left(segment_left),
        .seg_right(segment_right),
        .seg_y(segment_row),
        .seg_ink(segment_ink),
        .line_valid(row_valid),
        .line_gate(row_band_ready),
        .line_ready(row_mux_ready),
        .line_y(row_num),
        .line_ink(row_ink),
        .line_low(row_low),
        .line_high(row_high),
        .line_segments(row_segments_count),
        .band_valid(band_valid),
        .band_ready(band_ready),
        .band_left(band_left),
        .band_right(band_right),
        .band_first(band_first),
        .band_last(band_last),
        .band_ink(band_ink),
        .band_segments(band_segments),
        .band_lines(band_lines),
        .receipt_valid(receipt_valid),
        .receipt_ready(receipt_ready),
        .receipt_failed(frame_failed),
        .failure_code(failure_code),
        .failure_col(failure_col),
        .failure_row(failure_row),
        .pixels(pixels),
        .ink(ink),
        .low_clip(low_clip),
        .high_clip(high_clip),
        .segments(segments),
        .bands(bands),
        .rows(rows),
        .occupied_rows(occupied_rows),
        .quality(quality),
        .bbox_valid(bbox_valid),
        .bbox_left(bbox_left),
        .bbox_right(bbox_right),
        .bbox_first(bbox_first),
        .bbox_last(bbox_last),
        .select_receipt(select_receipt)
    );

    record_fifo #(.WIDTH(192)) queue(
        .clk(clk),
        .rst(rst),
        .push(enqueue),
        .push_ready(enqueue_ready),
        .push_data(record_payload),
        .pop_valid(dequeue_valid),
        .pop(dequeue),
        .pop_data(packet_payload),
        .count(queue_count),
        .high_water(high_water)
    );

    packet_stream output_stream(
        .clk(clk),
        .rst(rst),
        .record_valid(dequeue_valid),
        .record_take(dequeue),
        .record_data(packet_payload),
        .out_valid(stream_valid),
        .out_ready(stream_ready),
        .out_data(stream_data),
        .out_first(stream_first),
        .out_last(stream_last),
        .idle(packet_idle),
        .transmitted(packets_sent)
    );

    page_summary statistics(
        .clk(clk),
        .rst(rst),
        .page_start(opened),
        .pixel_accepted(sample_fire),
        .pixel_stalled(sample_valid && !sample_ready && page_busy),
        .segment_accepted(segment_fire),
        .row_accepted(row_fire),
        .band_accepted(band_fire),
        .packet_stalled(stream_valid && !stream_ready),
        .receipt_accepted(receipt_fire),
        .receipt_failed(frame_failed),
        .pages_ok(pages_ok),
        .pages_failed(pages_failed),
        .samples_received(samples_received),
        .samples_blocked(samples_blocked),
        .packets_blocked(packets_blocked),
        .current_samples(current_samples),
        .current_segments(current_segments),
        .current_lines(current_lines),
        .current_bands(current_bands),
        .last_samples(last_samples),
        .last_segments(last_segments),
        .last_lines(last_lines),
        .last_bands(last_bands),
        .last_failed(last_failed)
    );

    always @* begin
        case(status_addr)
            0: status_data = {16'd0, generation};
            1: status_data = {18'b0, capture_active, segment_busy, capture_valid,
                              packet_idle, cfg_open, cfg_complete, high_water,
                              queue_count, page_busy, page_ready};
            2: status_data = pages_ok;
            3: status_data = pages_failed;
            4: status_data = samples_received;
            5: status_data = samples_blocked;
            6: status_data = packets_blocked;
            7: status_data = packets_sent;
            8: status_data = {current_samples,current_segments};
            9: status_data = {current_lines,current_bands};
            10: status_data = {last_samples,last_segments};
            11: status_data = {last_lines,last_bands};
            12: status_data = {id,page_generation};
            13: status_data = {pixels,ink};
            14: status_data = {low_clip,high_clip};
            15: status_data = {segments,bands};
            16: status_data = {15'b0,last_failed,8'b0,quality};
            17: status_data = {3'b0,bbox_left,3'b0,bbox_right,2'b0,bbox_first,2'b0,bbox_last};
            default: status_data = 0;
        endcase
    end
endmodule
