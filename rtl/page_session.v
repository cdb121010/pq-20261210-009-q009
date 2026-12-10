
module page_session (
    input wire clk,
    input wire rst,
    input wire request,
    output wire request_ready,
    input wire [15:0] request_id,
    input wire [5:0] request_width,
    input wire [6:0] request_height,
    input wire [7:0] request_threshold,
    input wire [5:0] request_min_ink,
    input wire [5:0] request_join_gap,
    input wire [6:0] request_band_gap,
    input wire [15:0] calibration_version,
    input wire cfg_commit,
    input wire requested_abort,
    input wire capture_error,
    input wire [3:0] capture_error_code,
    input wire [4:0] capture_error_col,
    input wire [5:0] capture_error_row,
    input wire all_bands_finished,
    input wire receipt_ready,
    output reg opened,
    output reg cancel,
    output reg page_busy,
    output reg receipt_valid,
    output reg receipt_failed,
    output reg rejected,
    output reg [3:0] failure_code,
    output reg [4:0] failure_col,
    output reg [5:0] failure_row,
    output reg [15:0] page_id,
    output reg [15:0] page_generation,
    output reg [5:0] width,
    output reg [6:0] height,
    output reg [7:0] threshold,
    output reg [5:0] min_ink,
    output reg [5:0] join_gap,
    output reg [6:0] band_gap,
    output wire collecting
);
    localparam IDLE=0, OPEN=1, RUN=2, STOP=3, SEND=4;
    reg [2:0] state;
    wire legal = request_width != 0 && request_width <= 32 &&
                 request_height != 0 && request_height <= 64 &&
                 request_min_ink != 0 && request_min_ink <= request_width &&
                 request_join_gap < request_width &&
                 request_band_gap < request_height &&
                 request_threshold != 0 && request_threshold != 255;
    assign request_ready = state == IDLE && !cfg_commit;
    assign collecting = state == RUN;

    always @(posedge clk) begin
        if (rst) begin
            state <= IDLE;
            opened <= 0;
            cancel <= 0;
            page_busy <= 0;
            receipt_valid <= 0;
            receipt_failed <= 0;
            rejected <= 0;
            failure_code <= 0;
            failure_col <= 0;
            failure_row <= 0;
            page_id <= 0;
            page_generation <= 0;
            width <= 0;
            height <= 0;
            threshold <= 0;
            min_ink <= 0;
            join_gap <= 0;
            band_gap <= 0;
        end else begin
            opened <= 0;
            cancel <= 0;
            rejected <= 0;
            case (state)
                IDLE: begin
                    if (request && request_ready) begin
                        if (!legal || requested_abort) begin
                            rejected <= 1;
                        end else begin
                            page_busy <= 1;
                            page_id <= request_id;
                            page_generation <= calibration_version;
                            width <= request_width;
                            height <= request_height;
                            threshold <= request_threshold;
                            min_ink <= request_min_ink;
                            join_gap <= request_join_gap;
                            band_gap <= request_band_gap;
                            receipt_failed <= 0;
                            failure_code <= 0;
                            failure_col <= 0;
                            failure_row <= 0;
                            opened <= 1;
                            state <= OPEN;
                        end
                    end
                end
                OPEN: begin
                    state <= RUN;
                end
                RUN: begin
                    if (requested_abort || capture_error) begin
                        cancel <= 1;
                        receipt_failed <= 1;
                        if (capture_error) begin
                            failure_code <= capture_error_code;
                            failure_col <= capture_error_col;
                            failure_row <= capture_error_row;
                        end else begin
                            failure_code <= 3;
                            failure_col <= 0;
                            failure_row <= 0;
                        end
                        state <= STOP;
                    end else if (all_bands_finished) begin
                        receipt_valid <= 1;
                        state <= SEND;
                    end
                end
                STOP: begin
                    receipt_valid <= 1;
                    state <= SEND;
                end
                SEND: begin
                    if (receipt_ready) begin
                        receipt_valid <= 0;
                        page_busy <= 0;
                        state <= IDLE;
                    end
                end
                default: state <= IDLE;
            endcase
        end
    end
endmodule
