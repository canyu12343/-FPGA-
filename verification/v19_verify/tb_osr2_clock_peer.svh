// Additional behavior for the V10 two-slave SCCB test. The BFM sees
// SCL/SDA, not the internal request bus. Its PLL model is conditional on
// documented reset defaults and a 24 MHz oscillator. It is not silicon.
reg [7:0] control[1:2][16'h3000:16'h31ff];
reg [23:0] expected[0:259];
integer writes[1:2],reads[1:2],selected[1:2],highest[1:2],wake[1:2];
integer injection=0, victim=1, fired=0,release_order=0;
initial $readmemh("expected.hex",expected);

task automatic preset(input integer bus);
    begin
        control[bus][16'h3008]=8'h02;
        control[bus][16'h3034]=8'h1a;
        control[bus][16'h3035]=8'h11;
        control[bus][16'h3036]=8'h69;
        control[bus][16'h3037]=8'h03;
        control[bus][16'h3039]=0;
        control[bus][16'h3103]=0;
        control[bus][16'h3108]=8'h16;
    end
endtask

task automatic startup_write(input integer bus,input [15:0] sub,input [7:0] value);
    integer pre,mul,nominal;
    reg skip;
    begin
        if(writes[bus]<260)begin
            if({sub,value}!==expected[writes[bus]])$fatal(1,"bad ROM order eye=%0d index=%0d",bus,writes[bus]);
            writes[bus]=writes[bus]+1;
        end else if(sub==16'h3008 && value==8'h02)begin
            if(LEGACY || writes[1]!=260 || writes[2]!=260 || release_order+1!=bus ||
               selected[1]!=1 || selected[2]!=1)$fatal(1,"premature release");
            release_order=release_order+1;
            wake[bus]=wake[bus]+1;
        end
        if(sub==16'h3008 && value==8'h82)preset(bus);
        else if(sub>=16'h3000 && sub<16'h3200)begin
            skip=bus==victim && !fired && (
                (injection==1 && sub==16'h3008 && value==8'h42) ||
                (injection==2 && sub==16'h3037 && value==8'h14) ||
                (injection==3 && sub==16'h3036 && value==8'h62) ||
                (injection==4 && sub==16'h3037 && value==8'h13) ||
                (injection==5 && sub==16'h3103 && value==8'h03) ||
                (injection==8 && sub==16'h3008 && value==8'h02));
            if(skip)fired=1;
            else control[bus][sub]=value;
            if(sub==16'h3103 && value==8'h03)begin
                selected[bus]=selected[bus]+1;
                if(!LEGACY && (control[bus][16'h3008]!==8'h42 || reads[bus]!=12 ||
                   control[bus][16'h3034]!==8'h1a || control[bus][16'h3035]!==8'h11 ||
                   control[bus][16'h3036]!==8'h62 || control[bus][16'h3037]!==8'h13 ||
                   control[bus][16'h3108]!==8'h01 || writes[bus]!=260))
                    $fatal(1,"PLL selected too soon or wrong clocks reads=%0d",reads[bus]);
            end
            if(control[bus][16'h3103][1] && !control[bus][16'h3039][7])begin
                pre=control[bus][16'h3037]&15;
                mul=control[bus][16'h3036];
                if(pre==0)$fatal(1,"divider zero");
                nominal=24*mul/pre;
                if(nominal>highest[bus])highest[bus]=nominal;
                if(!LEGACY && 24*mul>800*pre)$fatal(1,"conditional VCO above limit");
            end
        end
    end
endtask

task automatic startup_read(input integer bus,input [15:0] sub,output [7:0] value);
    begin
        value=control[bus][sub];
        if(!LEGACY)begin
            case(reads[bus])
                0:if(sub!=16'h3008)$fatal(1,"standby missing");
                1:if(sub!=16'h3103)$fatal(1,"PAD check missing");
                2:if(sub!=16'h3039)$fatal(1,"PLL bypass check missing");
                3:if(sub!=16'h3037)$fatal(1,"temporary divider check missing");
                4:if(sub!=16'h3036)$fatal(1,"multiplier check missing");
                5:if(sub!=16'h3037)$fatal(1,"final divider check missing");
                6:if(sub!=16'h3034)$fatal(1,"bit mode check missing");
                7:if(sub!=16'h3035)$fatal(1,"system divider check missing");
                8:if(sub!=16'h3108)$fatal(1,"root divider check missing");
                9:if(sub!=16'h3008)$fatal(1,"standby lost");
                10:if(sub!=16'h3035)$fatal(1,"final system divider check missing");
                11:if(sub!=16'h3036)$fatal(1,"final multiplier check missing");
                12:if(sub!=16'h3103)$fatal(1,"PLL select check missing");
                13:if(sub!=16'h3008 || release_order!=2)$fatal(1,"wake check missing");
                default:$fatal(1,"unexpected boot read");
            endcase
            if(bus==victim && !fired)begin
                case(injection)
                    6:if(sub==16'h3039)begin value=8'h80;fired=1;end
                    7:if(sub==16'h3103)begin value=8'h02;fired=1;end
                    11:if(sub==16'h3034)begin value=8'h18;fired=1;end
                    12:if(sub==16'h3035)begin value=8'h21;fired=1;end
                    13:if(sub==16'h3108)begin value=8'h16;fired=1;end
                endcase
            end
            reads[bus]=reads[bus]+1;
        end
    end
endtask

task automatic clear_test;
    integer i;
    begin
        fired=0;release_order=0;
        for(i=1;i<=2;i=i+1)begin
            preset(i);writes[i]=0;reads[i]=0;selected[i]=0;highest[i]=0;wake[i]=0;
        end
    end
endtask

task automatic accepted_start;
    integer i;
    begin
        if(boot_fault!==0)$fatal(1,"unexpected guard failure");
        for(i=1;i<=2;i=i+1)begin
            if(writes[i]!=260 || control[i][16'h3037]!=8'h13 ||
               control[i][16'h3036]!=8'h62 || control[i][16'h3008]!=8'h02 ||
               control[i][16'h3103]!=8'h03)$fatal(1,"wrong terminal state");
            if(LEGACY && highest[i]!=840)$fatal(1,"missing reset-default counterexample");
            if(!LEGACY && (wake[i]!=1 || reads[i]!=14 || highest[i]!=784 || selected[i]!=1))
                $fatal(1,"incomplete guarded start");
        end
        $display("START legacy=%0d nominal=%0d,%0d readback=%0d,%0d release=%0d",LEGACY,highest[1],highest[2],reads[1],reads[2],release_order);
    end
endtask

task automatic negative;
    integer k;
    begin
        if(!fired && !SHORT_TIMEOUT)$fatal(1,"injection was not exercised");
        if(boot_fault!==1 || ca!==0 || cb!==0 || locked!==0 || ready!==0 || flip!==0 ||
           errs===0 || fb!=victim || (!SHORT_TIMEOUT && injection!=9 && !errs[3]) ||
           (SHORT_TIMEOUT && !errs[2]) || (injection==9 && !errs[victim-1]))
            $fatal(1,"failure allowed camera operation case=%0d eye=%0d",injection,victim);
        if(injection!=8 && release_order!=0)$fatal(1,"camera released after unsafe init");
        for(k=0;k<128;k=k+1)begin
            @(negedge clk);
            if(boot_fault!==1 || ready!==0 || locked!==0 || ca || cb)$fatal(1,"fault was not sticky");
        end
        $display("REJECT case=%0d eye=%0d reg=%04x flags=%x",injection,victim,addr,errs);
    end
endtask
