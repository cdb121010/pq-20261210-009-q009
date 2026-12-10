
module page_summary (
    input wire clk,
    input wire rst,
    input wire page_start,
    input wire pixel_accepted,
    input wire pixel_stalled,
    input wire segment_accepted,
    input wire row_accepted,
    input wire band_accepted,
    input wire packet_stalled,
    input wire receipt_accepted,
    input wire receipt_failed,
    output reg [31:0] pages_ok,
    output reg [31:0] pages_failed,
    output reg [31:0] samples_received,
    output reg [31:0] samples_blocked,
    output reg [31:0] packets_blocked,
    output reg [15:0] current_samples,
    output reg [15:0] current_segments,
    output reg [15:0] current_lines,
    output reg [15:0] current_bands,
    output reg [15:0] last_samples,
    output reg [15:0] last_segments,
    output reg [15:0] last_lines,
    output reg [15:0] last_bands,
    output reg last_failed
);
    function [31:0] inc32;
        input [31:0] number;
        begin
            inc32 = (&number) ? number : number + 1'b1;
        end
    endfunction
    function [15:0] inc16;
        input [15:0] number;
        begin
            inc16 = (&number) ? number : number + 1'b1;
        end
    endfunction

    always @(posedge clk) begin
        if (rst) begin
            pages_ok <= 0;
            pages_failed <= 0;
            samples_received <= 0;
            samples_blocked <= 0;
            packets_blocked <= 0;
            current_samples <= 0;
            current_segments <= 0;
            current_lines <= 0;
            current_bands <= 0;
            last_samples <= 0;
            last_segments <= 0;
            last_lines <= 0;
            last_bands <= 0;
            last_failed <= 0;
        end else begin
            if (pixel_accepted)
                samples_received <= inc32(samples_received);
            if (pixel_stalled)
                samples_blocked <= inc32(samples_blocked);
            if (packet_stalled)
                packets_blocked <= inc32(packets_blocked);
            if (page_start) begin
                current_samples <= 0;
                current_segments <= 0;
                current_lines <= 0;
                current_bands <= 0;
            end else begin
                if (pixel_accepted)
                    current_samples <= inc16(current_samples);
                if (segment_accepted)
                    current_segments <= inc16(current_segments);
                if (row_accepted)
                    current_lines <= inc16(current_lines);
                if (band_accepted)
                    current_bands <= inc16(current_bands);
            end
            if (receipt_accepted) begin
                if (receipt_failed)
                    pages_failed <= inc32(pages_failed);
                else
                    pages_ok <= inc32(pages_ok);
                last_samples <= current_samples;
                last_segments <= current_segments;
                last_lines <= current_lines;
                last_bands <= current_bands;
                last_failed <= receipt_failed;
            end
        end
    end
endmodule
