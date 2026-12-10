
`timescale 1ns/1ps
module tb_units;
    reg clk=0;
    always #2 clk=~clk;
    reg rst=1;
    reg [7:0] raw,dark,white,threshold;
    wire ink,low,high;
    wire [7:0] rel;
    classifier c(.raw(raw),.dark(dark),.white(white),.threshold(threshold),
                 .ink(ink),.clipped_low(low),.clipped_high(high),.relative(rel));
    reg [31:0] seed=32'h12345678;
    integer i;
    integer expected_relative,nd,nt,dn;
    reg expected;
    reg push=0,pop=0;
    reg [7:0] push_data=0;
    wire push_ready,pop_valid;
    wire [7:0] pop_data;
    wire [2:0] count, watermark;
    record_fifo #(.WIDTH(8),.DEPTH(3),.AW(2)) f(
        .clk(clk),.rst(rst),.push(push),.push_ready(push_ready),.push_data(push_data),
        .pop_valid(pop_valid),.pop(pop),.pop_data(pop_data),.count(count),.high_water(watermark)
    );
    reg page_start=0,row_accept=0,band_accept=0;
    reg [5:0] row_width=0,row_ink=0,row_lo=0,row_hi=0,row_seg=0;
    reg [4:0] band_left=0,band_right=0;
    reg [5:0] band_first=0,band_last=0;
    wire [15:0] measured_pixels,measured_ink,measured_low,measured_high,measured_segments,measured_bands;
    wire [6:0] measured_rows,occupied;
    wire bbox_valid;
    wire [4:0] bbox_left,bbox_right;
    wire [5:0] bbox_first,bbox_last;
    wire [7:0] quality;
    page_metrics m(
       .clk(clk),.rst(rst),.page_start(page_start),.row_accepted(row_accept),.width(row_width),
       .row_ink(row_ink),.row_low_clip(row_lo),.row_high_clip(row_hi),.row_segments(row_seg),
       .band_accepted(band_accept),.band_left(band_left),.band_right(band_right),
       .band_first(band_first),.band_last(band_last),
       .pixels(measured_pixels),.ink(measured_ink),.low_clip(measured_low),.high_clip(measured_high),
       .segments(measured_segments),.bands(measured_bands),.rows(measured_rows),.occupied_rows(occupied),
       .bbox_valid(bbox_valid),.bbox_left(bbox_left),.bbox_right(bbox_right),
       .bbox_first(bbox_first),.bbox_last(bbox_last),.quality(quality)
    );
    task check_class(input [7:0] r,d,w,t,input expected_ink,expected_low,expected_high);
        begin
            raw=r;dark=d;white=w;threshold=t;#1;
            if(ink!==expected_ink || low!==expected_low || high!==expected_high)
                $fatal(1,"classify raw %0d dark %0d white %0d got %b %b %b",r,d,w,ink,low,high);
        end
    endtask
    task fifo_step(input take,put,input [7:0] value, input [2:0] expected_size,
                   input expected_head,input [7:0] head);
        begin
            @(negedge clk);
            pop=take;push=put;push_data=value;
            @(posedge clk);#1;
            if(count!==expected_size || pop_valid!==expected_head ||
               (expected_head && pop_data!==head))
                $fatal(1,"fifo size %0d expected %0d head %h expected %h",count,expected_size,pop_data,head);
        end
    endtask
    task add_row(input [5:0] pixels,ones,below,above,words);
        begin
            @(negedge clk);
            row_width=pixels;
            row_ink=ones;
            row_lo=below;
            row_hi=above;
            row_seg=words;
            row_accept=1;
            @(posedge clk);#1;
            @(negedge clk);
            row_accept=0;
        end
    endtask
    task add_band(input [4:0] l,r,input [5:0] first,last);
        begin
            @(negedge clk);
            band_left=l;
            band_right=r;
            band_first=first;
            band_last=last;
            band_accept=1;
            @(posedge clk);#1;
            @(negedge clk);
            band_accept=0;
        end
    endtask
    task metrics_reset;
        begin
            @(negedge clk);
            page_start=1;
            @(posedge clk);#1;
            @(negedge clk);
            page_start=0;
            if(measured_rows!==0 || measured_pixels!==0 || bbox_valid || quality!==1)
                $fatal(1,"metrics did not reset on new page");
        end
    endtask
    initial begin
        repeat(2) @(negedge clk);
        rst=0;
        check_class(0,20,220,100,1,1,0);
        check_class(20,20,220,100,1,0,0);
        check_class(60,20,220,100,1,0,0);
        check_class(220,20,220,100,0,0,0);
        check_class(240,20,220,100,0,0,1);
        check_class(120,20,220,100,0,0,0);
        for(i=0;i<128;i=i+1) begin
            seed=(seed*1664525)+1013904223;
            raw=seed[7:0];
            seed=(seed*1664525)+1013904223;
            dark=seed[7:0]%128;
            seed=(seed*1664525)+1013904223;
            white=dark + (seed[6:0]+16)%112+16;
            threshold=seed[15:8];
            #1;
            nd=raw;
            nt=threshold;
            dn=dark;
            expected_relative=nd-dn;
            if(raw<=dark) expected_relative=0;
            if(raw>=white) expected_relative=white-dark;
            expected = raw<=dark || (raw<white && ((nd-dn)*255 <= (white-dn)*nt));
            if(rel!==expected_relative || ink!==expected || low!==(raw<dark) || high!==(raw>white))
                $fatal(1,"classifier arithmetic invariant at seed %08h",seed);
        end
        fifo_step(0,1,8'h31,1,1,8'h31);
        fifo_step(0,1,8'h41,2,1,8'h31);
        fifo_step(0,1,8'h59,3,1,8'h31);
        if(push_ready || watermark!==3) $fatal(1,"full depth bookkeeping");
        fifo_step(0,1,8'h26,3,1,8'h31);
        fifo_step(1,1,8'h26,3,1,8'h41);
        fifo_step(1,0,0,2,1,8'h59);
        fifo_step(1,0,0,1,1,8'h26);
        fifo_step(1,0,0,0,0,0);
        fifo_step(1,1,8'h53,1,1,8'h53);
        fifo_step(1,0,0,0,0,0);
        if(watermark!==3) $fatal(1,"high watermark lost");
        metrics_reset();
        add_row(32,2,2,2,0);
        if(quality!==1 || measured_rows!==1) $fatal(1,"boundary ratio should not set extra flags");
        add_row(32,1,1,4,1);
        if(quality!==11 || measured_pixels!==64 || measured_low!==3 || measured_high!==6 || occupied!==1)
            $fatal(1,"unexpected metrics without bbox");
        add_band(13,19,1,1);
        add_band(10,27,0,2);
        if(quality!==10 || bbox_left!==10 || bbox_right!==27 || bbox_first!==0 || bbox_last!==2)
            $fatal(1,"bbox aggregation lost extremes");
        if(measured_ink!==3 || measured_segments!==1 || measured_bands!==2)
            $fatal(1,"metrics counters failed");
        metrics_reset();
        add_row(10,6,0,0,2);
        add_band(1,7,0,0);
        if(quality!==4 || !bbox_valid || measured_ink!==6) $fatal(1,"dense quality expected");
        $display("PASS unit classifier random=%0d fifo-depth=%0d metrics-dense=%0d",i,watermark,quality);
        $finish;
    end
endmodule
