import io
p = "/mnt/d/紫光同创/sCPU_200H_queue/双发射WIP/sim/patch_s_lb3.py"
s = io.open(p, encoding="utf-8").read()
rep = [
    ("wire        cm      = lb_valid[cur]  && (lb_tag[cur]  == lt);",
     "wire        cm      = lb_valid[cur]  && (lb_tag[cur][11:0]  == lt);"),
    ("wire        om      = lb_valid[~cur] && (lb_tag[~cur] == lt);",
     "wire        om      = lb_valid[~cur] && (lb_tag[~cur][11:0] == lt);"),
    ("wire [27:0] lt      = pc[31:4];",
     "wire [11:0] lt      = pc[15:4];"),
    ("!(lb_valid[~cur] && (lb_tag[~cur] == pf_tag))",
     "!(lb_valid[~cur] && (lb_tag[~cur][11:0] == pf_tag[15:4]))"),
    ("&& (pf_tag != lb_tag[cur]);",
     "&& (pf_tag[15:4] != lb_tag[cur][11:0]);"),
]
for a, b in rep:
    assert a in s, "NOT FOUND: " + a
    s = s.replace(a, b)
out = "/mnt/d/紫光同创/sCPU_200H_queue/双发射WIP/sim/patch_s_lb8.py"
io.open(out, "w", encoding="utf-8").write(s)
print("lb8 written; narrowed compares:")
for ln in s.splitlines():
    if "[15:4]" in ln:
        print("   ", ln.strip())
