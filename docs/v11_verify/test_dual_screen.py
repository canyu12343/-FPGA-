"""Numeric receipt tests for independent UART + live E99 alignment. No hardware."""
from copy import deepcopy
from dev_pixels import require
from dual_screen import results,verified


def example():
    observations=[]
    messages=[]
    for i in range(12):
        fid=(0xfffffffa+i)&0xffffffff
        messages.extend([
          dict(kind="commit",pair=fid,verified=True,vts_lock=True,fg_pixels=34,loc_errors=0,
               y_l=115.,y_r=122.),
          dict(kind="regions",pair=fid,epoch=99,ok=True,fg=34),
          dict(kind="status",pair=fid,pipeline=True,preview=True,hdmi_init=True,hdmi_error=False,
               link_gate=True)])
        observations.append(dict(pair=fid,error=False,source=[115*192,122*192],
              level=2,found=True,face=False,solid=False,tick=i*900000,
              points=121,delta=.22,time=32.,loc=33.,commit=34.,live=dict(received=i)))
    return observations,messages


if __name__=="__main__":
    a,b=example()
    r=results(a,b,{})
    verified(r)
    require(r["sensor_hz"]==30. and r["confirmed_counts"]["confirmed"]==12,"clean fixture")
    def reject(book):
        try:verified(book)
        except ValueError:return
        raise AssertionError("incomplete check passed")
    reject(results(a,b[:-1],{}))
    reject(results(a,b+[b[-1]],{}))
    reject(results(a,b,{"crc_error":1}))
    for j,(k,v) in enumerate([("fg_pixels",33),("epoch",98),("hdmi_error",True),
                                ("y_l",116.),("ok",False),("preview",False)]):
        item=deepcopy(b)
        item[j][k]=v
        reject(results(a,item,{}))
    for k,v in (("time",50.00001),("live",{"received":0})):
        bad=deepcopy(a)
        bad[-1][k]=v
        reject(results(bad,b,{}))
    print("PASS dual output, sequence wrap and 11 isolated faults")
