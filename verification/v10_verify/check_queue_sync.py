"""Check both full six-bit Gray crossing chains in a routed VGA build.
The receipt checks the four banks. This checks each pin including bit 5.
No general CDC, skew or external timing sign-off is implied.
"""
from board_stage import BASE,read,need,sha,Path,re,sys
def verify(name):
    need(re.fullmatch(r"(?:(?:direct|camera)_\d{8}_\d{6}_\d{6}|board_\d{8}_\d{6}_\d{3})_s[123]",name),"id")
    d=BASE/name
    f=d/"prj_tasks/syn_1/synthesize/contest_board_v9_syn.vm"
    need(f.resolve()==f,"linked file")
    body,=[x for x in re.split(r"^module ",read(f),flags=re.M) if x.startswith("contest_queue_v10")]
    found={}
    for match in re.finditer(r"^[ \t]+GTP_DFF_R\s+.*?\\([wr]s[12]\[\d+\])\s+\(([^;]+)\);",body,flags=re.M):
        cell,signals=match.groups()
        need(cell not in found,"duplicate")
        pins=re.findall(r"\.(\w+)\s*\(([^)]+)\)",signals)
        need(len(pins)==4,"connections")
        found[cell]=dict(pins)
    expected={}
    for flow,clock,reset in (("r","nt_clk","rst"),("w","tx","trst")):
        for bit in range(6):
            src=f"{flow}g[{bit}]"
            for stage in (1,2):
                target=f"{flow}s{stage}[{bit}]"
                expected[target]=dict(D=src,Q=target,CLK=clock,R=reset)
                src=target
    need(expected==found,"unexpected DFFs "+str([k for k in set(found)|set(expected) if found.get(k)!=expected.get(k)]))
    print("PASS",name,len(found),"registers",sha(f),flush=True)
if __name__=="__main__":
    for run in sys.argv[1:]:verify(run)
