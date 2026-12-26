`timescale 1ns/1ps
// Synthetic stream bench. Compact cases also exercise the unchanged E98
// producer. The direct all-ones mask is an interface-width stress pattern.
module light_guard_tb;
    parameter integer W=100, H=60;
    localparam integer N=W*H, X0=W/10, Y0=H/10;
    reg clk=0, rst=1, launch=0, cancel=0, commit=0, use_pipe=0;
    reg [63:0] now_tick=100, capture_tick=0, alarm_capture_tick=0;
    reg [31:0] pair_id=0, alarm_pair=0;
    reg [15:0] warn_q6=64, danger_q6=128;
    reg src_valid=0, src_first=0, src_eol=0;
    reg [55:0] src_data=0;
    reg alarm_valid=0;
    reg [1:0] raw_global=2;
    reg [9:0] raw_sectors=10'h2aa;
    wire delayed, delayed_first, delayed_eol, pipe_fault;
    wire [55:0] delayed_data;
    axial_support_v11 #(.W(W),.H(H)) upstream(
        clk,rst || !use_pipe,launch,commit,cancel,src_valid,src_first,src_eol,
        src_data,delayed,delayed_first,delayed_eol,delayed_data,pipe_fault);
    wire valid=use_pipe ? delayed : src_valid;
    wire first=use_pipe ? delayed_first : src_first;
    wire eol=use_pipe ? delayed_eol : src_eol;
    wire [55:0] axis_data=use_pipe ? delayed_data : src_data;
    wire report_valid;
    wire [3:0] reject;
    wire [31:0] report_pair;
    wire [63:0] report_capture_tick, report_commit_tick;
    wire [1:0] report_global;
    wire [9:0] report_sectors;
    wire [15:0] meter_l, meter_r;
    wire [21:0] sample_sum_l, sample_sum_r;
    wire meter_dark, dark, dim, glare, stereo_light;
    wire [18:0] axis_total;
    wire [79:0] axis_counts, warn_counts, danger_counts;
    wire [4:0] observable, supported, disagreement, unknown;
    wire frame_unknown;
    osr2_light_guard_v19 #(.W(W),.H(H)) dut(.*);
    integer cycles=0, results=0, faults=0, emitted=0;

    task automatic demand(input reg ok, input string cause);
        if(ok!==1'b1)$fatal(1,"cycle %0d %s",cycles,cause);
    endtask

    task automatic cycle;
        begin
            if(use_pipe && delayed)emitted=emitted+1;
            #1 clk=1;
            #1 clk=0;
            cycles=cycles+1;
            now_tick=now_tick+64'd1;
            if(!report_valid)begin
                demand(unknown==31 && frame_unknown && !supported && !observable && !disagreement,
                       "stale support outside a report");
                demand(!axis_total && !axis_counts && !warn_counts && !danger_counts &&
                       !meter_l && !meter_r && !sample_sum_l && !sample_sum_r &&
                       !stereo_light && !dark && !dim && !glare && !meter_dark,
                       "evidence leaked across frame boundary");
                demand(report_global==3 && report_sectors==10'h3ff &&
                       !report_pair && !report_capture_tick && !report_commit_tick,
                       "stale alarm or timestamp");
            end
            if(use_pipe && !rst)demand(!pipe_fault,"unexpected producer fault");
        end
    endtask

    task automatic idle;
        begin
            launch=0; cancel=0; commit=0; alarm_valid=0;
            src_valid=0; src_first=0; src_eol=0; src_data=0;
        end
    endtask

    task automatic quiet;
        begin
            idle(); cycle();
            demand(!reject && !report_valid,"unexpected event or result held for two cycles");
        end
    endtask

    task automatic prepare;
        begin
            idle(); launch=1; pair_id=pair_id+32'd1; capture_tick=now_tick;
            alarm_pair=pair_id; alarm_capture_tick=capture_tick;
            raw_sectors=10'h2aa; raw_global=2;
            warn_q6=64; danger_q6=128; emitted=0;
        end
    endtask

    task automatic start_pair;
        begin
            prepare(); cycle(); idle();
            demand(!reject && !report_valid,"valid launch rejected");
        end
    endtask

    task automatic fail_case(input string name, input integer code);
        begin
            cycle();
            demand(reject==code && !report_valid,name);
            $display("FAULT %s %0d",name,reject);
            faults=faults+1;
            quiet();
        end
    endtask

    task automatic pixel(input integer n, input integer mode);
        integer x,y,s,j,full_index,sub_index;
        reg [7:0] l,r,c;
        reg [15:0] q;
        begin
            x=n%W; y=n/W; s=x/(W/5); j=y*(W/5)+(x%(W/5));
            full_index=(y-Y0)*(W-2*X0)+(x-X0);
            sub_index=((y-Y0)/4)*((W-2*X0)/4)+(x-X0)/4;
            l=80; r=90; c=8'h43; q=128;
            case(mode)
                0:begin l=255; r=255; q=6143; end
                1:begin l=0; r=0; c=0; q=n[0] ? 16'hffff : 0; end
                2:begin
                    l=33; r=33;
                    case(s)
                        0:q=j<23 ? 128 : 127;
                        1:q=j<24 ? 64 : 63;
                        2:q=1;
                        3:q=j<23 ? 64 : 63;
                        4:q=j>=N/5-24 ? 128 : 63;
                    endcase
                end
                3:begin l=1; r=2; end
                4:begin l=2; r=100; end
                5:begin l=59; r=60; end
                6,7:begin
                    l=34; r=34;
                    if((x-X0)%4==0 && (y-Y0)%4==0 && sub_index<(mode==6 ? 29 : 30))
                        l=248;
                end
                8,9:begin
                    l=sub_index<(mode==8 ? 156 : 157) ? 0 : 32; r=l;
                end
                10:begin l=32; r=32; end
                11:c=8'h42;
                12,13:begin l=full_index<(mode==12 ? 119 : 120) ? 248 : 2; r=2; end
                14,15:if(n>=(mode==14 ? 4096 : 4095))c=8'h42;
                16:q=63;
                21:begin q=16'hffff; c=0; l=2; r=1; end
                22:q=x<W/5 ? 127 : 500;
                23,25:begin q=1; l=sub_index<160 ? 0 : (mode==23 ? 66 : 65); r=l; end
                24:begin l=59; r=59; q=64; end
                26:if(j>=(s[0] ? 24 : 23))c=8'h42;
                28:begin l=0; r=0; q=16'hffff; c=0; end
                29:begin l=120; r=255; end
                default:begin end
            endcase
            // Deliberately unrelated rectified bytes detect wrong raw taps.
            src_data={c,q,8'hca,8'hfe,r,l};
            src_first=n==0; src_eol=x==W-1; src_valid=1;
        end
    endtask

    task automatic payload(input integer mode,input integer limit,input reg simultaneous);
        integer n;
        begin
            for(n=0;n<limit;n=n+1)begin
                if(mode==2 && (n==1 || n==W-1 || n==N-1))quiet();
                pixel(n,mode);
                commit=simultaneous && n==N-1; alarm_valid=commit;
                cycle();
                demand(!reject && report_valid==commit,"premature or missing report");
            end
            idle();
        end
    endtask

    task automatic success(input string name);
        begin
            demand(report_valid && !reject,"missing successful completion");
            demand(report_pair==pair_id && report_capture_tick==capture_tick &&
                   report_commit_tick==now_tick-64'd1,"wrong report timestamp");
            demand(report_sectors==raw_sectors && report_global==raw_global,
                   "original alarm was altered");
            $display("REPORT %s %0d %0d %0d %0d %0d %0d %0d %0d %0d %0d %0d %0d %0d %0d %0d %0d %0d %0d %0d %0d %0d %0d",
                name,report_pair,report_commit_tick-report_capture_tick,
                report_global,report_sectors,meter_l,meter_r,sample_sum_l,sample_sum_r,
                meter_dark,dark,dim,glare,stereo_light,axis_total,axis_counts,warn_counts,
                danger_counts,observable,supported,disagreement,unknown,frame_unknown);
            results=results+1;
            quiet();
        end
    endtask

    task automatic positive(input string name,input integer mode);
        integer waits;
        begin
            use_pipe=(mode>=20 && mode<=22);
            start_pair();
            if(mode==2)begin
                raw_sectors=10'h246;
                // Launch-time constants must remain bound to this pair.
                warn_q6=1; danger_q6=2;
            end
            if(mode==16 || mode==23 || mode==25 || mode==27)begin raw_global=0; raw_sectors=0; end
            if(mode==17)begin raw_global=3; raw_sectors=10'h3ff; end
            if(mode==21)begin raw_global=3; raw_sectors=0; end
            if(mode==22)raw_sectors=10'h2a9;
            if(mode==24)begin raw_global=1; raw_sectors=10'h155; end
            if(use_pipe)begin
                payload(mode,N,0);
                waits=0;
                while(emitted<N && waits<5*W+40)begin quiet(); waits=waits+1; end
                demand(emitted==N,"incomplete aligned raster");
                commit=1; alarm_valid=1; cycle();
            end else if(mode==19)begin
                payload(mode,N,0);
                now_tick=capture_tick+64'd1350000;
                commit=1; alarm_valid=1; cycle();
            end else payload(mode,N,1);
            success(name);
            use_pipe=0;
        end
    endtask

    task automatic malformed;
        begin
            prepare(); warn_q6=0; fail_case("zero_threshold",3);
            prepare(); danger_q6=63; fail_case("inverted_threshold",3);
            prepare(); danger_q6=6144; fail_case("reserved_threshold",3);
            prepare(); capture_tick=now_tick+1; fail_case("future_capture",4);
            prepare(); capture_tick=now_tick-64'd1350001; fail_case("old_launch",4);
            prepare(); src_valid=1; fail_case("launch_pixel_collision",2);
            start_pair(); launch=1; fail_case("double_launch",2);
            start_pair(); pixel(0,0); src_first=0; fail_case("missing_first",6);
            start_pair(); pixel(0,0); src_eol=1; fail_case("early_eol",6);
            start_pair(); payload(0,W-1,0); pixel(W-1,0); src_eol=0; fail_case("missing_eol",6);
            start_pair(); payload(0,W,0); pixel(W,0); src_first=1; fail_case("second_first",6);
            start_pair(); pixel(0,0); src_data[47:32]=6144; fail_case("reserved_q",7);
            start_pair(); pixel(0,0); src_data[47:32]=0; fail_case("zero_q_support",7);
            start_pair(); pixel(0,0); src_data[47:32]=16'hffff; fail_case("missing_q_support",7);
            start_pair(); pixel(0,0); src_data[55:48]=8'h53; fail_case("filled_support",7);
            start_pair(); pixel(0,0); src_data[55:48]=8'h03; fail_case("weak_support",7);
            start_pair(); pixel(0,0); pair_id=pair_id+1; fail_case("pixel_pair_mix",5);
            start_pair(); pixel(0,0); capture_tick=capture_tick-1; fail_case("pixel_stamp_mix",5);
            start_pair(); now_tick=capture_tick; fail_case("stalled_clock",4);
            start_pair(); quiet(); now_tick=capture_tick-1; fail_case("backwards_clock",4);
            start_pair(); now_tick=capture_tick+64'd1350001; fail_case("missing_end_timeout",4);
            start_pair(); payload(0,N-1,0); commit=1; alarm_valid=1; fail_case("short_commit",8);
            start_pair(); payload(0,N,0); pixel(0,0); fail_case("extra_pixel",6);
            start_pair(); payload(0,N,0); commit=1; fail_case("no_alarm",9);
            start_pair(); payload(0,N,0); commit=1; alarm_valid=1;
            alarm_pair=alarm_pair-1; fail_case("stale_alarm_pair",9);
            start_pair(); payload(0,N,0); commit=1; alarm_valid=1;
            alarm_capture_tick=alarm_capture_tick-1; fail_case("stale_alarm_time",9);
            start_pair(); payload(0,N,0); commit=1; alarm_valid=1;
            now_tick=capture_tick+64'd1350001; fail_case("late_commit",4);
            start_pair(); payload(0,N-1,0); pixel(N-1,0); commit=1; alarm_valid=1;
            cancel=1; fail_case("cancel_at_last",1);
            commit=1; alarm_valid=1; fail_case("orphan_commit",10);
            pixel(0,0); fail_case("orphan_pixel",10);
            start_pair(); payload(0,N/2,0); rst=1; quiet(); rst=0;
            commit=1; alarm_valid=1; fail_case("reset_mid_frame",10);
        end
    endtask

    reg [63:0] saved_tick;
    initial begin
        quiet(); rst=0;
        if(W==640 && H==480)begin
            positive("vga_extreme",0);
        end else if(W==100 && H==60)begin
            pair_id=32'hfffffffe; now_tick=64'hfffffffffffffff0;
            positive("clock_wrap",18);
            saved_tick=capture_tick;
            positive("pair_wrap",2);
            prepare(); pair_id=0; fail_case("duplicate_pair",4);
            prepare(); capture_tick=saved_tick; fail_case("prior_capture",4);
            positive("black",1);
            positive("dark_dense",3);
            positive("one_eye",4);
            positive("meter_at_60",5);
            positive("glare_below",6);
            positive("glare_at",7);
            positive("dim_at_65",8);
            positive("dim_above_65",9);
            positive("host_below_33",10);
            positive("no_axis",11);
            positive("meter_clip_below",12);
            positive("meter_clip_at",13);
            positive("coverage_4096",14);
            positive("coverage_4095",15);
            positive("clear",16);
            positive("unknown_raw",17);
            positive("exact_deadline",19);
            positive("host_at_22",23);
            positive("host_below_22",25);
            positive("warning_at_64",24);
            positive("sparse_23_24",26);
            positive("contradicted_clear",27);
            positive("unobserved_alarm",28);
            positive("right_glare",29);
            malformed();
            positive("after_abort",1);
            positive("e98_flat",20);
            positive("e98_blank",21);
            use_pipe=1;
            start_pair(); payload(20,N/2,0); cancel=1; fail_case("producer_cancel",1);
            positive("e98_seam",22);
        end else begin
            prepare(); fail_case("invalid_geometry",3);
        end
        $display("DONE %0d %0d %0d %0d %0d",W,H,cycles,results,faults);
        $finish;
    end
endmodule
