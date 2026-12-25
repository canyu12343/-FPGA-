"""Consumer-count frame admission experiment. Run median_probe.py first."""
from pathlib import Path
import subprocess,os
os.chdir(Path(__file__).resolve().parents[2])
out=Path('.sim_out/v4_audit').resolve()
if os.name=='nt':
    os.environ['PATH']=r'D:\cerc01\oss-cad-suite\bin;D:\cerc01\oss-cad-suite\lib;'+os.environ['PATH']
    for k in ['TMP','TEMP','TMPDIR']: os.environ[k]=str(out)
tb=(out/'new0.v').read_text(encoding='utf8')
start=tb.index('    if (0>0)')
end=tb.index('    end\n    @(posedge clk); in_v<=0;',start)
tb=tb[:start]+'''    if (frame==0) begin
      @(posedge clk); in_v<=0; in_sof<=0; in_eol<=0;
      while (out_cnt<NPIX) @(negedge clk);
    end
'''+tb[end:]
tb=tb.replace('integer out_cnt = 0','integer side_err=0; initial begin repeat(8000) @(posedge clk); $display("timeout"); $finish; end\ninteger out_cnt = 0')
tb=tb.replace('if (out_cnt < 2*NPIX) begin','''if (out_cnt < 2*NPIX) begin
             if (out_sof !== ((out_cnt%NPIX)==0) || out_eol !== ((out_cnt%IMG_W)==IMG_W-1)
                || out_luma !== mem_l[out_cnt%NPIX]) side_err=side_err+1;
             if ((out_cnt%NPIX)==NPIX-1 && (out_raw_inv!==324 || out_med_inv!==210)) side_err=side_err+1;''')
tb=tb.replace('if (out_cnt == 2*NPIX','''$display("sof/eol/luma/final counters errors=%0d",side_err);
        if (side_err==0 && out_cnt == 2*NPIX''')
(out/'gate.v').write_text(tb,encoding='utf8')
subprocess.run(['iverilog','-g2001','-s','tb_sgm_5path_wta_fused','-o',out/'gate.vvp',out/'gate.v','hardware/fpga_core/ad_census7_omni.v',out/'candidate.v'],check=True)
r=subprocess.check_output(['vvp',out/'gate.vvp'],text=True)
print(r)
assert 'PASS' in r
