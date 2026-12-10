
`timescale 1ns/1ps
module tb_core;
    reg clk=0;
    always #5 clk=~clk;
    reg rst=1;
    reg cfg_begin=0, cfg_valid=0, cfg_commit=0, cfg_discard=0;
    reg [4:0] cfg_col=0;
    reg [7:0] cfg_dark=0,cfg_white=0;
    wire cfg_open,cfg_complete,cfg_error,cfg_committed;
    wire [15:0] generation;
    reg page_request=0,page_abort=0;
    wire page_ready,page_busy,page_rejected;
    reg [15:0] page_tag=0;
    reg [5:0] page_width=0,page_min_ink=1,page_join_gap=0;
    reg [6:0] page_height=0,page_band_gap=0;
    reg [7:0] page_threshold=100;
    reg sample_valid=0;
    wire sample_ready;
    reg [7:0] sample_gray=0;
    reg sample_end_line=0,sample_end_page=0;
    wire stream_valid,stream_first,stream_last;
    reg stream_ready=0;
    wire [31:0] stream_data;
    reg [4:0] status_addr=0;
    wire [31:0] status_data;
    integer packet_total=0;
    integer word=0;
    integer cycle=0;
    integer ready_mode=0;
    integer stalled=0;
    reg previous_stalled=0;
    reg [31:0] previous_data;
    reg previous_first,previous_last;
    reg [31:0] received [0:4095];
    reg [31:0] expected [0:4095];
    integer expected_total=0;
    integer verified=0;
    integer k;
    reader_scanner dut(.*);

    always @(negedge clk) begin
        if (ready_mode==0)
            stream_ready=1;
        else if (ready_mode==1)
            stream_ready=0;
        else
            stream_ready=(cycle%7==1 || cycle%7==2 || cycle%7==5);
    end
    always @(posedge clk) begin
        if (!rst) begin
            cycle=cycle+1;
            if(previous_stalled) begin
                if(!stream_valid || stream_data !== previous_data ||
                   stream_first !== previous_first || stream_last !== previous_last)
                    $fatal(1,"stream changed while stalled");
            end
            previous_stalled=stream_valid && !stream_ready;
            if(previous_stalled) begin
                stalled=stalled+1;
                previous_data=stream_data;
                previous_first=stream_first;
                previous_last=stream_last;
            end
            if(stream_valid && stream_ready) begin
                if(stream_first !== (word==0) || stream_last !== (word==5))
                    $fatal(1,"wrong first/last at packet %0d word %0d", packet_total,word);
                received[packet_total*6+word]=stream_data;
                if(word==5) begin
                    word=0;
                    packet_total=packet_total+1;
                end else word=word+1;
            end
        end else begin
            previous_stalled=0;
            word=0;
        end
    end

    task tick;
        begin
            @(posedge clk); #1;
        end
    endtask
    task expect_packet(
        input [31:0] a,b,c,d,e,f
    );
        begin
            expected[expected_total*6]=a;
            expected[expected_total*6+1]=b;
            expected[expected_total*6+2]=c;
            expected[expected_total*6+3]=d;
            expected[expected_total*6+4]=e;
            expected[expected_total*6+5]=f;
            expected_total=expected_total+1;
        end
    endtask
    task expect_seg(input [15:0] id, gen,input [7:0] l,r,y,c);
        begin
            expect_packet(32'h01000000,{gen,id},{l,r,y,c},0,0,0);
        end
    endtask
    task expect_line(input [15:0] id,gen,input [7:0] y,ink,segments,
                     input [15:0] lo,hi);
        begin
            expect_packet(32'h02000000,{gen,id},{y,ink,segments,8'h0},{lo,hi},0,0);
        end
    endtask
    task expect_band(input [15:0] id,gen,input [7:0] l,r,a,b,
                     input [15:0] ink,segments,input [31:0] lines);
        begin
            expect_packet(32'h03000000,{gen,id},{l,r,a,b},{ink,segments},lines,0);
        end
    endtask
    task expect_page(input [15:0] id,gen,input [7:0] flags,l,r,input [15:0] pixels,ink,lo,hi,
                     input [7:0] rows,occupied,first,last,input [15:0] segments,bands);
        begin
            expect_packet({8'h04,flags,l,r},{gen,id},{pixels,ink},{lo,hi},
                          {rows,occupied,first,last},{segments,bands});
        end
    endtask
    task wait_records;
        integer timeout;
        begin
            timeout=0;
            while((packet_total<expected_total || page_busy) && timeout<15000) begin
                tick();
                timeout=timeout+1;
            end
            if(timeout==15000) $fatal(1,"timeout waiting records got %0d expected %0d",packet_total,expected_total);
            repeat(10) tick();
            if(packet_total!==expected_total) $fatal(1,"extra records %0d vs %0d",packet_total,expected_total);
            for(k=verified*6;k<expected_total*6;k=k+1) begin
                if(received[k]!==expected[k])
                    $fatal(1,"packet %0d word %0d got %08h expected %08h",k/6,k%6,received[k],expected[k]);
            end
            verified=expected_total;
        end
    endtask
    task page(input [15:0] id,input [5:0] w, input [6:0] h,
              input [7:0] threshold,input [5:0] minimum,gap,input [6:0] vertical);
        begin
            @(negedge clk);
            page_tag=id;
            page_width=w;
            page_height=h;
            page_threshold=threshold;
            page_min_ink=minimum;
            page_join_gap=gap;
            page_band_gap=vertical;
            page_request=1;
            while(!page_ready) tick();
            tick();
            if (page_rejected) $fatal(1,"page %0d rejected",id);
            @(negedge clk); page_request=0;
            while(!sample_ready) tick();
        end
    endtask
    task pixel(input [7:0] gray,input line_end,page_end);
        integer attempts;
        begin
            @(negedge clk);
            sample_valid=1;
            sample_gray=gray;
            sample_end_line=line_end;
            sample_end_page=page_end;
            attempts=0;
            while(!sample_ready && attempts < 10000) begin
                @(negedge clk);
                attempts=attempts+1;
            end
            if(attempts>=10000) $fatal(1,"input stalled");
            tick();
            @(negedge clk); sample_valid=0;
        end
    endtask
    task row(input [31:0] bits,input integer width,input last);
        integer x;
        begin
            for(x=0;x<width;x=x+1)
                pixel(bits[x]?8'd20:8'd230,x==width-1,last && x==width-1);
        end
    endtask
    task read_status(input [4:0] addr,input [31:0] value);
        begin
            status_addr=addr;
            #1;
            if(status_data!==value) $fatal(1,"status %0d got %08h wanted %08h",addr,status_data,value);
        end
    endtask
    task cfg_begin_pulse;
        begin
            @(negedge clk); cfg_begin=1;
            tick();
            @(negedge clk); cfg_begin=0;
            if(!cfg_open) $fatal(1,"calibration transaction did not open");
        end
    endtask
    task cfg_entry(input [4:0] col,input [7:0] black,white);
        begin
            @(negedge clk);
            cfg_valid=1;
            cfg_col=col;
            cfg_dark=black;
            cfg_white=white;
            tick();
            @(negedge clk); cfg_valid=0;
            if(cfg_error) $fatal(1,"valid calibration entry refused");
        end
    endtask
    task try_commit(input ok);
        begin
            @(negedge clk); cfg_commit=1;
            tick();
            if(cfg_committed!==ok || cfg_error===ok) $fatal(1,"configuration result unexpected");
            @(negedge clk); cfg_commit=0;
        end
    endtask

    task run_grouping;
        begin
            ready_mode=2;
            page(16'h10,8,5,100,2,1,1);
            row(32'h00000017,8,0);
            row(32'h00000000,8,0);
            row(32'h000000c0,8,0);
            row(32'h00000000,8,0);
            row(32'h00000001,8,1);
            expect_seg(16'h10,0,0,4,0,4);
            expect_line(16'h10,0,0,4,1,0,0);
            expect_line(16'h10,0,1,0,0,0,0);
            expect_seg(16'h10,0,6,7,2,2);
            expect_line(16'h10,0,2,2,1,0,0);
            expect_line(16'h10,0,3,0,0,0,0);
            expect_line(16'h10,0,4,1,0,0,0);
            expect_band(16'h10,0,0,7,0,2,6,2,2);
            expect_page(16'h10,0,0,0,7,40,7,0,0,5,2,0,2,2,1);
            wait_records();
            if(stalled==0) $fatal(1,"test did not exercise downstream backpressure");
            read_status(2,1);
            read_status(3,0);
            read_status(10,{16'd40,16'd2});
            read_status(11,{16'd5,16'd1});
            $display("GROUPING packets=%0d stalled=%0d",packet_total,stalled);
        end
    endtask

    task run_calibration;
        integer col;
        begin
            ready_mode=0;
            cfg_begin_pulse();
            cfg_entry(0,80,180);
            try_commit(0);
            for(col=1;col<32;col=col+1)
                cfg_entry(col[4:0],80,180);
            if(!cfg_complete) $fatal(1,"configuration completeness missing");
            try_commit(1);
            if(generation!=1) $fatal(1,"generation did not advance");
            page(16'h20,4,2,127,1,0,0);
            cfg_begin_pulse();
            for(col=0;col<32;col=col+1)
                cfg_entry(col[4:0],0,200);
            try_commit(0);
            pixel(50,0,0);
            pixel(120,0,0);
            pixel(170,0,0);
            pixel(201,1,0);
            pixel(110,0,0);
            pixel(130,0,0);
            pixel(140,0,0);
            pixel(150,1,1);
            expect_seg(16'h20,1,0,1,0,2);
            expect_line(16'h20,1,0,2,1,1,1);
            expect_seg(16'h20,1,0,0,1,1);
            expect_line(16'h20,1,1,1,1,0,0);
            expect_band(16'h20,1,0,1,0,1,3,2,2);
            expect_page(16'h20,1,8,0,1,8,3,1,1,2,2,0,1,2,1);
            wait_records();
            try_commit(1);
            if (generation!=2) $fatal(1,"second generation missing");
            page(16'h21,2,1,127,1,0,0);
            pixel(120,0,0);
            pixel(150,1,1);
            expect_line(16'h21,2,0,0,0,0,0);
            expect_page(16'h21,2,3,0,0,2,0,0,0,1,0,0,0,0,0);
            wait_records();
            read_status(0,2);
            read_status(2,3);
            $display("CALIBRATION generations=1,2 clipped=2 new-page-empty");
        end
    endtask

    task run_abort;
        begin
            ready_mode=0;
            page(16'h30,4,2,127,1,0,0);
            pixel(0,0,0);
            pixel(0,1,0);
            expect_packet(32'h05010010,{16'd2,16'h30},0,0,32'h00000100,0);
            wait_records();
            read_status(3,1);
            read_status(10,{16'd2,16'd0});
            read_status(11,0);
            page(16'h31,3,1,127,1,0,0);
            pixel(0,0,0);
            @(negedge clk);page_abort=1;
            tick();
            @(negedge clk);page_abort=0;
            expect_packet(32'h05030030,{16'd2,16'h31},0,0,0,0);
            wait_records();
            read_status(3,2);
            read_status(10,{16'd1,16'd0});
            page(16'h32,1,1,127,1,0,0);
            pixel(0,1,1);
            expect_seg(16'h32,2,0,0,0,1);
            expect_line(16'h32,2,0,1,1,0,0);
            expect_band(16'h32,2,0,0,0,0,1,1,1);
            expect_page(16'h32,2,4,0,0,1,1,0,0,1,1,0,0,1,1);
            wait_records();
            read_status(2,4);
            $display("RECOVERY malformed=1 abort=1 following-page=complete");
        end
    endtask
    task run_full_width;
        integer y,x;
        begin
            ready_mode=2;
            page(16'h40,32,4,127,1,0,0);
            for(y=0;y<4;y=y+1) begin
                for(x=0;x<32;x=x+1)
                    pixel(x%2==0 ? 20:230,x==31,y==3 && x==31);
                for(x=0;x<32;x=x+2)
                    expect_seg(16'h40,2,x,x,y,1);
                expect_line(16'h40,2,y,16,16,0,16);
            end
            expect_band(16'h40,2,0,30,0,3,64,64,4);
            expect_page(16'h40,2,8,0,30,128,64,0,64,4,4,0,3,64,1);
            wait_records();
            read_status(10,{16'd128,16'd64});
            read_status(11,{16'd4,16'd1});
            status_addr=1;
            #1;
            if(status_data[7:5]!==3'd4) $fatal(1,"expected full queue watermark got %08h",status_data);
            $display("FULL_WIDTH segments=64 pixels=128 high_water=%0d",status_data[7:5]);
        end
    endtask
    task run_page_overlap;
        integer old_count;
        begin
            @(negedge clk);
            ready_mode=1;
            page(16'h50,1,1,127,1,0,0);
            old_count=packet_total;
            pixel(10,1,1);
            expect_seg(16'h50,2,0,0,0,1);
            expect_line(16'h50,2,0,1,1,0,0);
            expect_band(16'h50,2,0,0,0,0,1,1,1);
            expect_page(16'h50,2,4,0,0,1,1,0,0,1,1,0,0,1,1);
            repeat(35) tick();
            if(page_busy || !stream_valid || packet_total!==old_count)
                $fatal(1,"receipt queued behind backpressure did not release the page");
            read_status(2,6);
            cfg_begin_pulse();
            for(k=0;k<32;k=k+1)
                cfg_entry(k[4:0],40,220);
            try_commit(1);
            if(generation!==3 || !stream_valid)
                $fatal(1,"bank change while packets drain lost old packets");
            ready_mode=2;
            page(16'h51,2,1,127,1,0,0);
            pixel(25,0,0);
            pixel(125,1,1);
            expect_seg(16'h51,3,0,1,0,2);
            expect_line(16'h51,3,0,2,1,1,0);
            expect_band(16'h51,3,0,1,0,0,2,1,1);
            expect_page(16'h51,3,12,0,1,2,2,1,0,1,1,0,0,1,1);
            wait_records();
            read_status(2,7);
            read_status(12,{16'h51,16'd3});
            $display("DRAIN old=%0d next=%0d current-generation=%0d",16'h50,16'h51,generation);
        end
    endtask
    task run_rejection_and_final_marker;
        begin
            ready_mode=0;
            @(negedge clk);
            page_width=0;
            page_height=1;
            page_request=1;
            tick();
            if(!page_rejected || page_busy || sample_ready)
                $fatal(1,"invalid dimensions left a running page");
            @(negedge clk);
            page_request=0;
            tick();
            if(page_rejected)
                $fatal(1,"reject status must be an event pulse");
            page(16'h52,1,1,127,1,0,0);
            pixel(100,1,0);
            expect_packet(32'h05020020,{16'd3,16'h52},0,0,0,0);
            wait_records();
            read_status(3,3);
            read_status(10,{16'd1,16'd0});
            read_status(11,0);
            if(packet_total<100)
                $fatal(1,"acceptance packet coverage incomplete");
            $display("MARKER invalid-size-rejected final-marker-code=2");
        end
    endtask
    initial begin
        if($test$plusargs("acceptance")) begin
            $dumpfile("build/acceptance.vcd");
            $dumpvars(0,tb_core);
        end
        repeat(3) tick();
        @(negedge clk);rst=0;
        run_grouping();
        run_calibration();
        run_abort();
        run_full_width();
        run_page_overlap();
        run_rejection_and_final_marker();
        $display("PASS core verified=%0d cycles=%0d",verified,cycle);
        $finish;
    end
    initial begin
        #10000000;
        $fatal(1,"global timeout");
    end
endmodule
