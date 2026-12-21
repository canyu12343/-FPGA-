// Exercise the exact staged meter, including cancellation and VTS priority.
`timescale 1ns/1ps
module tb_highlight_v11;
reg clk=0,rst=1,launch=0,cancel=0,fire=0,eol=0,commit=0,permit=1;
reg [7:0] l=0,r=0;
reg [19:0] exposure=15680;
reg [9:0] gain=248;
wire pause,apply;
wire [19:0] ne;
wire [9:0] ng;
wire [15:0] yl,yr;
wire [7:0] sl,sr,decision,changes;
integer i,pulses=0,seq=0;
exposure_meter_v10 #(.STREAK(2),.QUIET_FRAMES(2),.X0(4),.X1(60),.Y0(4),.Y1(44)) meter(
    clk,rst,launch,cancel,fire,eol,commit,l,r,exposure,gain,permit,
    pause,apply,ne,ng,yl,yr,sl,sr,decision,changes);
always #1 clk=~clk;
always @(posedge clk) if(apply)pulses<=pulses+1;
reg [15:0] memory[0:64*48*64-1];
reg [39:0] expect_row[0:63];
task tick; begin @(negedge clk);end endtask
task automatic run_frame(input integer which,input integer veto,input integer want);
integer row,col,at;
begin
    launch=1;tick;launch=0;
    at=64*48*which;
    for(row=0;row<48;row=row+1)begin
        for(col=0;col<64;col=col+1)begin
            if((col+17*row+which)%19==7) begin
                fire=0;l=255;r=255;eol=1;tick;
            end
            fire=1;eol=col==63;
            {l,r}=memory[at];at=at+1;tick;
        end
    end
    fire=0;eol=0;
    commit=1;
    #0.01;
    if(meter.good!==1 || {meter.flat_area,meter.bright,meter.dark,yl,yr}!==expect_row[which][34:0])
        $fatal(1,"observation %d measured %h expected %h",which,{meter.flat_area,meter.bright,meter.dark,yl,yr},expect_row[which]);
    if(want>=0 && decision[6]!==want[0])$fatal(1,"decide seq=%d pattern=%d",seq,which);
    tick;commit=0;
    if(veto==1)permit=0;
    if(veto==2)cancel=1;
    #0.01;
    if(want>=0 && (pause!==want[0] || apply!==(want==1 && veto==0)))$fatal(1,"request %d",which);
    if(apply)begin
        if(!want || ng<16 || ng>248 || ne<16 || ne>15680)$fatal(1,"limits");
        if(which==1 && (ng!=186 || ne!=15680))$fatal(1,"local gain step");
        if(which==3 && (ng!=24 || ne!=15680))$fatal(1,"global under step");
        if(which==2 && (ng!=16 || ne!=11760))$fatal(1,"global over step");
    end
    tick;cancel=0;permit=1;seq=seq+1;
    if(apply || pause)$fatal(1,"stuck");
end
endtask
initial begin
    $readmemh("eye.hex",memory);
    $readmemh("truth.hex",expect_row);
    repeat(3)tick;
    rst=0;tick;
    // Miss, local, servo pre-emption; neither veto increments the count.
    run_frame(0,0,0);run_frame(1,0,0);run_frame(1,1,1);
    run_frame(1,0,0);run_frame(1,2,1);
    if(changes || pulses)$fatal(1,"veto");
    run_frame(1,0,0);run_frame(1,0,1);
    if(changes!=1 || pulses!=1)$fatal(1,"local");
    // Two quiet commits then a fresh streak.
    gain=16;
    run_frame(2,0,0);run_frame(2,0,0);run_frame(2,0,0);run_frame(2,0,1);
    run_frame(3,0,0);run_frame(3,0,0);run_frame(3,0,0);run_frame(3,0,1);
    if(changes!=3 || pulses!=3)$fatal(1,"global");
    rst=1;tick;rst=0;
    launch=1;tick;launch=0;
    repeat(1177)begin l=255;r=255;fire=1;tick;end
    fire=0;commit=1;#0.01;
    if(meter.good || pause || decision[6])$fatal(1,"short pair");
    tick;commit=0;cancel=1;tick;cancel=0;
    permit=0;
    for(i=0;i<64;i=i+1)begin permit=0;run_frame(i,0,0);end
    if(changes || pulses!=3)$fatal(1,"disabled");
    $display("PASS %0d frames, sustained highlights, global controls, cooldown, partial, gate and bubbles",seq);
    $finish;
end
endmodule
