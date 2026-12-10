
module calibration #(
    parameter COLS = 32,
    parameter XW = 5
)(
    input wire clk,
    input wire rst,
    input wire page_busy,
    input wire begin_cfg,
    input wire cfg_valid,
    input wire [XW-1:0] cfg_col,
    input wire [7:0] cfg_dark,
    input wire [7:0] cfg_white,
    input wire commit_cfg,
    input wire discard_cfg,
    output reg cfg_open,
    output reg cfg_error,
    output reg cfg_committed,
    output wire cfg_complete,
    output reg [15:0] generation,
    input wire [XW-1:0] sample_col,
    output wire [7:0] dark,
    output wire [7:0] white
);
    reg bank;
    reg initialized;
    reg [COLS-1:0] written;
    reg [7:0] dark0 [0:COLS-1];
    reg [7:0] dark1 [0:COLS-1];
    reg [7:0] white0 [0:COLS-1];
    reg [7:0] white1 [0:COLS-1];
    wire valid_value = cfg_white >= cfg_dark && cfg_white - cfg_dark >= 8'd16;
    assign cfg_complete = &written;
    assign dark = !initialized ? 8'd0 : bank ? dark1[sample_col] : dark0[sample_col];
    assign white = !initialized ? 8'd255 : bank ? white1[sample_col] : white0[sample_col];

    always @(posedge clk) begin
        if (rst) begin
            bank <= 0;
            initialized <= 0;
            generation <= 0;
            written <= 0;
            cfg_open <= 0;
            cfg_error <= 0;
            cfg_committed <= 0;
        end else begin
            cfg_error <= 0;
            cfg_committed <= 0;
            if (discard_cfg) begin
                if (!cfg_open || begin_cfg || cfg_valid || commit_cfg)
                    cfg_error <= 1;
                else begin
                    cfg_open <= 0;
                    written <= 0;
                end
            end else if (begin_cfg) begin
                if (cfg_open || cfg_valid || commit_cfg)
                    cfg_error <= 1;
                else begin
                    cfg_open <= 1;
                    written <= 0;
                end
            end else if (cfg_valid) begin
                if (!cfg_open || commit_cfg || !valid_value || cfg_col >= COLS)
                    cfg_error <= 1;
                else begin
                    if (bank) begin
                        dark0[cfg_col] <= cfg_dark;
                        white0[cfg_col] <= cfg_white;
                    end else begin
                        dark1[cfg_col] <= cfg_dark;
                        white1[cfg_col] <= cfg_white;
                    end
                    written[cfg_col] <= 1;
                end
            end else if (commit_cfg) begin
                if (!cfg_open || !cfg_complete || page_busy || generation == 16'hffff)
                    cfg_error <= 1;
                else begin
                    bank <= ~bank;
                    initialized <= 1;
                    generation <= generation + 1'b1;
                    cfg_open <= 0;
                    written <= 0;
                    cfg_committed <= 1;
                end
            end
        end
    end
endmodule
