// Minimal open-drain SCCB target with OV5640-style Group-0 staging.
// One HREF per model line. 0x380E/F affect the next frame only at VSYNC.
// The two targets start with different exposures. A controller which merely
// rereads the shadow before VSYNC must not pass this fixture.
module sensor_model_v9 #(parameter CLOCKS=24, OTHER=0, VTS_SCALE=1)(
  input clk,rst,input wire [31:0] initial_offset,input corrupt_vts,
  input scl,inout sda,output reg vs,href,vs_toggle,
  output reg [15:0] applied,output reg [15:0] launches,
  output [19:0] exposure,output [9:0] gain
);
    reg [7:0] regs[0:65535];
    reg [7:0] values[0:7];
    reg [15:0] addr[0:7];
    reg [15:0] sub;
    reg [7:0] buf_reg,readback;
    reg last_sda,last_scl,release_sda;
    reg open,closed,pending;
    integer count,st,bits,phase,timer,j;
    assign sda=release_sda ? 1'bz : 1'b0;
    assign exposure={regs[16'h3500][3:0],regs[16'h3501],regs[16'h3502]};
    assign gain={regs[16'h350A][1:0],regs[16'h350B]};
    task automatic store(input [15:0] a,input [7:0] v);
      begin
        if(a==16'h3212)begin
          case(v)
            0:begin if(open || closed || pending)$fatal(1,"group overlap");open=1;count=0;end
            8'h10:begin if(!open)$fatal(1,"end before hold");open=0;closed=1;end
            8'ha0:begin
              if(!closed || (count!=6 && count!=2))$fatal(1,"invalid group %d",count);
              closed=0;pending=1;launches=launches+1;
            end
            default:$fatal(1,"unknown 3212");
          endcase
        end else if(open)begin
          if(count>=8)$fatal(1,"group overflow");
          addr[count]=a;values[count]=v;count=count+1;
        end else regs[a]=v;
      end
    endtask
    // Update model on falling system edges to avoid races with its master.
    always @(negedge clk) begin
      if(rst)begin
        regs[16'h300A]=8'h56;regs[16'h300B]=8'h40;
        regs[16'h3500]=0;regs[16'h3501]=OTHER ? 8'h08:8'h1f;
        regs[16'h3502]=OTHER ? 8'hf0:8'h40;
        regs[16'h350A]=0;regs[16'h350B]=OTHER ? 8'h19:8'h3c;
        regs[16'h380E]=3;regs[16'h380F]=8'hd8;
        vs=0;href=0;vs_toggle=0;applied=984;launches=0;
        open=0;closed=0;pending=0;count=0;
        last_sda=1;last_scl=1;release_sda=1;bits=0;sub=0;st=0;buf_reg=0;
        phase=0;timer=128+initial_offset;
      end else begin
        vs=0;href=0;
        if(timer==0)begin
          vs=1;vs_toggle=~vs_toggle;phase=0;
          if(pending)begin
            for(j=0;j<count;j=j+1)regs[addr[j]]=values[j];
            pending=0;
          end
          applied={regs[16'h380E],regs[16'h380F]};
          if(applied<984 || applied>992)$fatal(1,"out-of-range VTS %d",applied);
          timer=(CLOCKS*applied)/VTS_SCALE;
        end
        if(phase>=3*CLOCKS && phase<483*CLOCKS)href=(phase%CLOCKS)<12;
        timer=timer-1;phase=phase+1;
        if(scl && last_scl && last_sda && !sda)begin st=1;bits=0;release_sda=1;end
        else if(scl && last_scl && !last_sda && sda)begin st=0;bits=0;release_sda=1;end
        else if(!last_scl && scl && st!=0)begin
          if(st==5)begin
            bits=bits+1;if(bits==9)begin st=0;bits=0;end
          end else if(bits<8)begin buf_reg={buf_reg[6:0],sda};bits=bits+1;end
          else begin
            bits=0;
            case(st)
              1: begin
                if(buf_reg[7:1]!=7'h3c)$fatal(1,"unexpected SCCB target %h",buf_reg);
                st=buf_reg[0]?5:2;
              end
              2:begin sub[15:8]=buf_reg;st=3;end
              3:begin sub[7:0]=buf_reg;st=4;end
              4:begin store(sub,buf_reg);sub=sub+1'b1;end
            endcase
          end
        end else if(last_scl && !scl && st!=0)begin
          if(st==5 && bits<8)begin
            if(pending)$fatal(1,"read before launch %h",sub);
            readback=regs[sub];
            if(corrupt_vts && sub==16'h380f)readback=readback^1;
            release_sda=readback[7-bits];
          end else release_sda=(bits!=8 || st==5);
        end
        last_scl=scl;last_sda=sda;
      end
    end
endmodule

