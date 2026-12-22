"""Calibrate the subpixel *response* in a controlled synthetic instrument test.

Each image is a textured slanted plane. Generate both images by Fourier
translation of the same band-limited signal. Never interpolate or shift
disparity maps as test inputs. Every row is a different subpixel phase.
"""
import argparse
from collections import Counter
from pathlib import Path
import os
import subprocess
import re
from dev_pixels import RESULTS, stamp, require, np, sha, store, cv2
from metric_trial import CODE, trial_path, verify
from geometry_v11 import support_profile
from udp_contest_v9 import reliable

SETS = ("smooth","fine","low_contrast","vertical")
H,W=480,640


def pair(group,k):
    # Rectification residual on the right image in the vertical control only.
    dy = [-.45,.45][k%2] if group=="vertical" else 0.
    width = {"fine":.78,"smooth":1.45}.get(group,1.1)
    amplitude = 13. if group=="low_contrast" else 37.
    std = [1.,1.,2.,2.,1.,1.,2.,2.][k]
    d0 = (6.,6.,9.,9.,19.,19.,36.,36.)[k]
    gen = np.random.default_rng(463811+k)
    x,y = np.fft.fftfreq(W),np.fft.fftfreq(H)
    freq = (y[:,None]**2+x[None,:]**2)
    carrier = np.fft.fft2(gen.standard_normal((H,W)))*np.exp(-2.*np.pi**2*freq*width**2)
    carrier[:,W//2]=0.
    carrier[H//2]=0.
    left = np.fft.ifft2(carrier).real
    sign = 1. if k%2 else -1.
    # d(x,y) affine in y is an exact perspective plane for rectified pinholes.
    # Span about four to eleven pixels for the farthest, a few pixels at each range.
    shift = d0+(np.arange(H)-240.)*sign/64.
    right_spectrum = np.fft.ifft(carrier*np.exp(2j*np.pi*y[:,None]*dy),axis=0)
    right = np.fft.ifft(right_spectrum*np.exp(2j*np.pi*shift[:,None]*x),axis=1).real
    gain = amplitude/left.std()
    l = 125.+gain*left+gen.normal(0.,std,left.shape)
    r = 130.+.94*gain*right+gen.normal(0.,std,left.shape)
    return (np.clip(np.rint(np.stack((l,r),2)),0,255).astype("u1"),
            np.rint(shift*64.).astype("i4"))


def details(codes,truth):
    q,flag = codes["disp_q"],codes["conf"]
    axis = support_profile.reference(q,flag)
    require(np.array_equal(axis,flag&1),"support")
    diff = q.astype("i4")-truth[:,None]
    margin = np.zeros((H,W),bool)
    margin[48:-48,108:-24] = True
    valid = reliable(q,flag) & ((flag&192)==192) & margin
    profile = []
    for mask in (valid,valid&axis):
        rows = []
        for phase in range(64):
            select = (truth&63)==phase
            d = diff[select][mask[select]]
            ok = abs(d)<64
            v = d[ok].astype("f8")
            hist = np.bincount(d[ok]+63,minlength=127)
            rows.append(dict(pool=int(margin[select].sum()),n=len(d),bad=int((~ok).sum()),
                       bias=float(v.mean()) if v.size else None, histogram=hist.tolist()))
        profile.append(rows)
    return profile


def run(build):
    cv2.setNumThreads(1)
    lock = verify(build)
    source = sha(Path(__file__))
    directory = build/("phase_"+stamp())
    directory.mkdir()
    print(directory,flush=True)
    env = dict(os.environ)
    if os.name=="nt":
        env["PATH"] = env.get("PG200_MINGW","D:/computer/mingw64/bin")+";"+env["PATH"]
    output = {}
    for group in SETS:
        child = directory/group
        child.mkdir()
        inputs,truth = zip(*(pair(group,k) for k in range(8)))
        np.asarray(inputs).tofile(child/"eyes.bin")
        with (child/"driver.txt").open("xb") as f:
            result = subprocess.run([str(build/"obj/metric.exe"),"eyes.bin","codes.bin"],env=env,
                cwd=child,stdout=f,stderr=subprocess.STDOUT,timeout=1800,
                creationflags=getattr(subprocess,"BELOW_NORMAL_PRIORITY_CLASS",0))
        record = (child/"driver.txt").read_text(errors="replace")
        require(result.returncode==0 and
             re.findall(r"PASS frame=(\d+) tx=307200 rx=307200",record)==list("12345678"), "incomplete")
        codes = np.fromfile(child/"codes.bin",CODE).reshape(8,H,W)
        info = [details(c,t) for c,t in zip(codes,truth)]
        summary = []
        for i in (0,1):
            counts = Counter()
            phase = np.zeros((64,127))
            for frame in info:
                for px,row in enumerate(frame[i]):
                    counts.update({j:row[j] for j in ["pool","n","bad"]})
                    phase[px]+=row["histogram"]
            p = np.arange(-63.,64.)
            bias = phase@p/np.maximum(1.,phase.sum(axis=1))
            summary.append(dict(**counts,peak_mean_px=float(abs(bias).max()/64.),
                           mae_px=float((phase@abs(p)).sum()/max(1,phase.sum())/64.)))
        output[group] = dict(eyes=sha(child/"eyes.bin"),codes=sha(child/"codes.bin"),
                             driver=sha(child/"driver.txt"),frames=info,summary=summary)
        store(child/"phase.json",output[group])
        print(group,summary,flush=True)
    require(verify(build)==lock and sha(Path(__file__))==source,"changed during trial")
    path = RESULTS/("metric_phase_"+stamp()+".json")
    print(directory.name,path.name,store(path,dict(wave=source,rtl=lock,run=directory.name,
            synthetic=True,live=False,groups=output)))


if __name__=="__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("build")
    run(trial_path(parser.parse_args().build))
