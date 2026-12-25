// Stream against an independent Python mask. Check output on accepted
// pixels, including deliberately empty rows, final drain and midline reset.
module tb_scene_gate_v11;
    reg clk=0,rst_n=0,valid=0,sof=0,eol=0;
    reg [15:0] q=0;
    reg [7:0] c=0;
    wire ov,os,oe,fg,err;
    wire [15:0] oq;
    wire [8:0] witness;
    scene_gate_v11 dut(clk,rst_n,valid,sof,eol,q,c,ov,os,oe,fg,oq,err,witness);
    reg [24:0] samples [0:307199];
    integer index,seen=0,pos=0,cycles=0,expected=0,rows=0,count=0;
    task pulse;
        begin
            #1;clk=1;#1;
            if(rst_n && ov)begin
                if(seen>=307200 || os!==(seen==0) || oe!==(seen%640==639) ||
                  oq!==samples[seen][15:0] || fg!==samples[seen][24])begin
                    $display("FAIL %d q %h exp %h mask %b exp %b",seen,oq,samples[seen][15:0],fg,samples[seen][24]);
                    $fatal(1,"invalid output");
                end
                if(fg)count=count+1;
                seen=seen+1;
            end
            if(!rst_n && (ov || err || fg))$fatal(1,"reset");
            clk=0;#1;cycles=cycles+1;
        end
    endtask
    task send;
        begin
            q=samples[pos][15:0];c=samples[pos][23:16];
            valid=1;sof=(pos==0);eol=(pos%640==639);pulse();pos=pos+1;
        end
    endtask
    initial begin
        $readmemh("stim.hex",samples);
        if(!$value$plusargs("ROWS=%d",rows))$fatal(1,"support count");
        if(!$value$plusargs("COUNT=%d",expected))$fatal(1,"expected foreground");
        repeat(4)pulse();
        rst_n=1;
        // Bad event, then early cancellation. The new frame must not
        // reuse a single pixel from either the fault or interrupted row.
        valid=1;sof=0;eol=1;pulse();if(!err)$fatal(1,"missing marker fault");
        rst_n=0;pulse();rst_n=1;pos=0;
        repeat(1863)send();
        rst_n=0;valid=0;sof=0;eol=0;pulse();
        rst_n=1;pos=0;seen=0;count=0;
        while(pos<307200)begin
            if((pos%137)==0 && pos>10000 && pos<180000)begin
                valid=0;sof=0;eol=0;repeat(4)pulse();
            end
            if((pos%640)==638 && pos<55000)begin valid=0;repeat(5)pulse();end
            send();
            if(err)$fatal(1,"protocol");
        end
        valid=0;sof=0;eol=0;
        repeat(660)pulse();
        if(err || ov || seen!=307200 || count!=expected || witness!=rows)$fatal(1,"drain");
        $display("PASS scene %d pixels %d fg %d supported rows %d ticks",seen,count,witness,cycles);
        $finish;
    end
endmodule
