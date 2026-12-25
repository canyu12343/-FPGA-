"""Generate a temporary Verilog-2001 candidate, run RTL/GOLD and stress tests. No project edits."""
from pathlib import Path
import os, subprocess, shutil, random, re
ROOT=Path(__file__).resolve().parents[2]
OUT=ROOT/'.sim_out/v4_audit'
OUT.mkdir(parents=True,exist_ok=True)
os.chdir(ROOT)
if os.name=='nt':
    os.environ['PATH']=r'D:\cerc01\oss-cad-suite\bin;D:\cerc01\oss-cad-suite\lib;'+os.environ['PATH']
    for var in ['TMP','TEMP','TMPDIR']: os.environ[var]=str(OUT)
raw=[]
def merge(i,n,r):
    if 2*r<n:
        merge(i,n,r*2)
        merge(i+r,n,r*2)
        raw.extend((j,j+r) for j in range(i+r,i+n-r,2*r))
    else: raw.append((i,i+r))
def sortnet(i,n):
    if n>1:
        sortnet(i,n//2)
        sortnet(i+n//2,n//2)
        merge(i,n,1)
sortnet(0,32)
used=[0]*25
layers=[]
for i,j in raw:
    if j>=25: continue
    k=max(used[i],used[j])
    if k>=len(layers): layers.append([])
    layers[k].append((i,j))
    used[i]=used[j]=k+1
live=set(range(2,14))
stages=[]
for layer in reversed(layers):
    kept=[(i,j) for i,j in layer if i in live or j in live]
    stages.insert(0,(sorted(live),kept))
    for i,j in kept: live.update([i,j])
assert len(stages)==15 and len(live)==25
print('comparators full32 / pad-pruned / rank-pruned',len(raw),sum(map(len,layers)),sum(len(k) for _,k in stages))
print('CEs by stage', [len(k) for _,k in stages], 'registered words M1..M15',sum(len(l) for l,k in stages))
rnd=random.Random(258)
for t in range(20000):
    n=t%26
    a=[rnd.randrange(2 if t%3==0 else 1009) for _ in range(n)]+[1023]*(25-n)
    rnd.shuffle(a)
    correct=sorted(a)
    for _,k in stages:
        for i,j in k:
            if a[i]>a[j]: a[i],a[j]=a[j],a[i]
    assert a[2:14]==correct[2:14]
print('rank test 20000 PASS')
src=Path('hardware/fpga_core/sgm_5path_wta_fused.v').read_text('utf-8-sig')
def build():
    # Input contract v3 D<=128 Q4 with 16'hffff invalid, D bits parameterized
    h=src[:src.index('    function [400-1:0] odd_even_5passes')]
    h+=src[src.index('    reg [399:0] s0_vec;'):src.index('    reg         p1_v,')]
    h=re.sub(r'^.*s0_vcnt.*\n','',h,flags=re.M)
    body=['localparam MW=(DMAX<=32)?9:((DMAX<=64)?10:11);',
          'reg [15:0] valpipe; reg [47:0] tag [0:15]; reg [24:0] mask; reg [2:0] nrow [0:4];',
          'reg [3:0] na, nb; reg [2:0] nc; reg [4:0] count [3:15];',
          'reg p5_v; reg [11:0] p5_x,p5_y; reg [15:0] p5_raw; reg [7:0] p5_lum; reg [4:0] p5_vc;',
          'reg [MW-1:0] ma, mb, med_c; integer ii;']
    seq=['if (!rst_n) begin valpipe <= 0; p5_v <= 0; end else begin',
         'valpipe <= {valpipe[14:0],m1_emit}; p5_v <= valpipe[15]; end',
         'tag[0] <= {m1_cx,m1_cy,mwin[2][3],lwin[3]};',
         'for(ii=1;ii<16;ii=ii+1) tag[ii]<=tag[ii-1];',
         '{p5_x,p5_y,p5_raw,p5_lum}<=tag[15];']
    for i in range(25):
        body.append(f'reg [MW-1:0] a0_{i};')
        seq.append(f'a0_{i} <= s0_vec[{16*i} +: MW]; mask[{i}] <= s0_vec[{16*i} +: 16] != INVALID_Q4;')
    for i in range(5):
        seq.append(f'nrow[{i}] <= ' + '+'.join(f"{{2'b0,mask[{i*5+j}]}}" for j in range(5))+';')
    seq+=['na<=nrow[0]+nrow[1]; nb<=nrow[2]+nrow[3]; nc<=nrow[4];',
          'count[3]<=na+nb+nc; for(ii=4;ii<16;ii=ii+1) count[ii]<=count[ii-1]; p5_vc<=count[15];']
    for s,(wires,ce) in enumerate(stages,1):
        val={i:f'a{s-1}_{i}' for i in range(25)}
        for i,j in ce:
            x,y=val[i],val[j]
            val[i],val[j]=f'({x} < {y}) ? {x} : {y}',f'({x} < {y}) ? {y} : {x}'
        for i in wires:
            body.append(f'reg [MW-1:0] a{s}_{i};')
            seq.append(f'a{s}_{i} <= {val[i]};')
    seq+=['case(count[15][4:1])']
    for m in range(2,13):
        seq.append(f'  {m}: begin ma<=a15_{max(2,m-1)}; mb<=a15_{m}; med_c<=a15_{m+1}; end')
    seq+=['  default: begin ma<=0; mb<=0; med_c<=0; end','endcase']
    body+=['always @(posedge clk) begin',*seq,'end',
           'wire [MW+1:0] trim_sum = ma+{mb,1\'b0}+med_c+2\'d2;',
           'wire [15:0] med_pick=(p5_vc>=7)?trim_sum[MW+1:2]:((p5_vc>=5)?mb:INVALID_Q4);']
    return h+'\n'.join(body)+'\n'+src[src.index('    reg [19:0] raw_inv_acc,'):src.index('        p1_v <=')]+src[src.index('        raw_inv_acc <= 20\'d0;'):src.index('        p1_v <= m1_emit;')]+src[src.index('        out_valid <= p5_v;'):]
cand=OUT/'candidate.v'
cand.write_text(build(),encoding='utf8')
tb=Path('hardware/fpga_core/tb_sgm_5path_wta_fused.v').read_text('utf-8-sig')
def run(name,source,bench):
    test=OUT/(name+'.v')
    test.write_text(bench,encoding='utf8')
    cmd=['iverilog','-g2001','-s','tb_sgm_5path_wta_fused','-o',str(OUT/(name+'.vvp')),str(test),'hardware/fpga_core/ad_census7_omni.v',str(source)]
    subprocess.run(cmd,check=True)
    res=subprocess.check_output(['vvp',cmd[5]],text=True)
    print(name,res.strip())
    return res
assert 'PASS' in run('gold',cand,tb)
# Original stimulus inserts four blank clocks per line. Repeat two frames, varying interframe gap.
def stress(gap):
    b=tb.replace('integer y, x, idx;', 'integer y, x, idx, frame;').replace('for (y = 0;', 'for (frame=0; frame<2; frame=frame+1) begin\n for (y = 0;')
    b=b[:b.index('        @(posedge clk);',b.index('in_r   <= mem_r[idx];'))]+'''end
    if (GAP>0) begin
       @(posedge clk); in_v<=0; in_sof<=0; in_eol<=0; repeat (GAP-1) @(posedge clk);
    end
    end
    @(posedge clk); in_v<=0; in_sof<=0; in_eol<=0;
    '''.replace('GAP',str(gap))+b[b.index('repeat (600)'):]
    b=b.replace('out_cnt < NPIX','out_cnt < 2*NPIX').replace('[out_cnt]','[out_cnt%NPIX]').replace('out_cnt == NPIX','out_cnt == 2*NPIX').replace('out_cnt, NPIX,','out_cnt, 2*NPIX,')
    return b
for gap in [0,256]:
    for tag,s in [('v3','hardware/fpga_core/sgm_5path_wta_fused.v'),('new',cand)]:
        res=run(tag+str(gap),s,stress(gap))
        if gap: assert 'PASS' in res


