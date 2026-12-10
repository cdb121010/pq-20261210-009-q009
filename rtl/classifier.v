
module classifier (
    input wire [7:0] raw,
    input wire [7:0] dark,
    input wire [7:0] white,
    input wire [7:0] threshold,
    output wire ink,
    output wire clipped_low,
    output wire clipped_high,
    output wire [7:0] relative
);
    wire [8:0] span = {1'b0, white} - {1'b0, dark};
    wire [8:0] delta = {1'b0, raw} - {1'b0, dark};
    wire [15:0] scaled_delta = delta[7:0] * 8'd255;
    wire [15:0] scaled_threshold = span[7:0] * threshold;
    assign clipped_low = raw < dark;
    assign clipped_high = raw > white;
    assign relative = raw <= dark ? 8'd0 :
                      raw >= white ? span[7:0] : delta[7:0];
    assign ink = raw <= dark ? 1'b1 :
                 raw >= white ? 1'b0 : scaled_delta <= scaled_threshold;
endmodule
