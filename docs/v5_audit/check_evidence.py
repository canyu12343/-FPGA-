"""Verify archived v5 audit figures, links and thresholds. Standard library only."""
from pathlib import Path
import csv, math, re

p=Path(__file__).resolve().parent
def read(path):
    return path.read_text(encoding="utf-8-sig")
def rows(name):
    return list(csv.DictReader(read(p/(name+".csv")).splitlines()))
for name,count in [('base',24),('more',12),('patch',16),('temporal',8),('validation',20),('fixed',8),('verify_fixed',20),('static_input',4)]:
    data=rows(name)
    assert len(data)==count,(name,len(data))
    for row in data:
        limit={500:1,1000:1.5,2000:2,3000:3}[int(row['z'])]
        passed=all(0<=float(row[k])<limit for k in 'LWHV')
        assert int(row['pass'])==passed,(name,row)
    print(name,count,'rows checked')
def report(name,data,expected):
    hits=sum(int(r['pass']) for r in data)
    print(name,hits,'/',len(data))
    assert (hits,len(data))==expected
report('A VGA',[r for r in rows('base') if r['tag']=='w640d64q4'],(1,4))
report('A fixed',[r for r in rows('fixed') if r['tag']=='fixed'],(4,4))
report('A 960',[r for r in rows('verify_fixed') if r['tag']=='A'],(3,4))
for name in ['validation','verify_fixed']:
    data=[r for r in rows(name) if r.get('case',r.get('tag'))!='A']
    report(name,data,(13,16))
    misses={(r.get('case',r.get('tag')),r['z']) for r in data if r['pass']=='0'}
    assert misses=={('D','3000'),('E','2000'),('E','3000')}
report('static follow-up',rows('static_input'),(3,4))
for w,h,fmt,fps,expected in [(640,480,[1,1,1,1,2],30,494.208),(960,540,[1,1,2],30,544.32),(960,540,[1,2],60,816.48),(1280,720,[1,2],30,710.208),(1280,720,[1,1,2],30,946.944),(1280,720,[1,1,2],20,631.296)]:
    mbps=8*h*fps*sum(w*b+90*math.ceil(w*b/1280) for b in fmt)/1e6
    assert math.isclose(mbps,expected)
doc=read(p.parent/'OMNISTEREO_V5_PERF_PLAN.md')
links=re.findall(r'\]\(([^)]+)\)',doc)
for link in links:
    assert (p.parent/link).is_dir() if link.endswith("/") else (p.parent/link).is_file(),link
print(len(links),'document links checked')
table=0
for i,line in enumerate(doc.splitlines(),1):
    if not line.startswith('|'):
        table=0
        continue
    cols=line.count('|')
    if table:assert table==cols,(i,line)
    table=cols
assert doc.count(chr(96)*3)%2==0
print("Archived metrics and plan structure OK")

# Cross-check the printed development table against raw L/W/H/V including volume.
tags='w640d64q4 w640d64q6 w960d96q6 w1280d96q4 w1280d96q6 D128 eight robust cross burst16 ncc7log ncc11log geometryOnly fixed'.split()
all_rows=[r for name in ('base','more','patch','temporal','fixed') for r in rows(name)]
table=[line for line in doc.splitlines() if line.startswith('|') and re.search(r'\|\**[0-4]/4\**\|$',line)]
assert len(tags)==len(table)
for tag,line in zip(tags,table):
    data=sorted([r for r in all_rows if r['tag']==tag],key=lambda r:int(r['z']))
    assert len(data)==4
    cols=line.replace('*','').split('|')
    assert int(cols[6][0])==sum(int(r['pass']) for r in data)
    for cell,r in zip(cols[2:6],data):
        mae,err=cell.split(' / ')
        assert abs(float(mae)-float(r['mae']))<=0.0000501,(tag,cell,r)
        val=max(float(r[k]) for k in 'LWHV')
        assert (err=='拒测' if math.isnan(val) else abs(float(err)-val)<=0.000501),(tag,cell,r)
print('All 56 development table cells verified')
