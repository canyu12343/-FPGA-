"""Numeric witnesses for ambiguous front folds, all in the current exposure."""
import math

FIELDS=("proposals","height_gap","depth_gap","normal_px","end_fraction","doublet",
        "first","second","inside","known","same","split","coverage","farther","median_px","closed")


def supported(obs):
    try:
        if set(obs)!=set(FIELDS) or not all(type(a) in (float,int) and math.isfinite(a)
                                            and a>=0. for a in obs.values()):return False
        n,h,d,j,s,p,a,b,i,k,t,g,mask,far,mae,valid=[obs[f] for f in FIELDS]
        if any(int(x)!=x for x in (i,k,t,g,mask)):return False
        return (n==2 and h<=2.<d and j<=1. and s<=.05 and p==1 and max(a,b)<=2. and
                33>=i>=16 and t<=4 and 14<=g<=k<=i and g*2>k and t+g<=k and
                0<mask<16 and int(mask).bit_count()>=3 and .5<far<=1. and mae<1. and valid==1)
    except (TypeError,ValueError,OverflowError):return False


CROSSING=("rear_mm","normal_scale","eye_gap_px","mad_px","support","height_mm","height_mad_px",
          "lateral","pairs","foot_mm","foot_scale","depth_change","height_change","front_scale",
          "depth_scale","checked")
STRIPE=("jump_px","known","continuations","ends","laterals","match_px","new_known","new_ends","verified")


def valid_record(value):
    try:
        mode=value["roof_mode"]
        if mode=="recovered":
            if not supported(value.get("roof_proof")) or "crossing" not in value or "stripe" in value:return False
        elif mode!="direct" or "roof_proof" in value:return False
        if "crossing" in value:
            r=value["crossing"]
            if set(r)!=set(CROSSING) or not all(type(x) in (float,int) and math.isfinite(x)
                                                for x in r.values()):return False
            u,k,g,m,n,h,s,f,p,b,t,d,y,a,q,ok=[r[j] for j in CROSSING]
            if (ok!=1 or min(k,a,q)<=0 or abs(u)>.75*k or not 0<=g<.55 or not 0<=m<.55 or
                not 23<=n<=51 or n!=int(n) or max(abs(d),abs(y))>2. or t<0 or
                (abs(b)>=t if t>0 else b!=0)):return False
            if mode=="recovered":
                if not (abs(h)<1.5*a and 0<=s<.9 and f in (3,4) and
                        p==int(p) and 7<=p<=3*f):return False
            elif any((h,s,f,p)):return False
        if "stripe" in value:
            r=value["stripe"]
            if set(r)!=set(STRIPE) or not all(type(x) in (float,int) and math.isfinite(x)
                                              and x>=0 for x in r.values()):return False
            jump,n,s,e,mask,res,k,b,ok=[r[j] for j in STRIPE]
            if not (jump>=1. and mask==15 and 33>=n>=s+e and s>=17 and 4*s>=3*n and
                    res<=1. and 33>=k>=b>=17 and b*4>=3*k and ok==1):return False
            if any(v!=int(v) for v in (n,s,e,k,b)):return False
        return True
    except (TypeError,ValueError,KeyError,OverflowError):return False
