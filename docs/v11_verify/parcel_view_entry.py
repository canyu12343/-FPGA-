"""Interactive clients only. Never open a second UDP socket or program the board."""
from http.client import HTTPConnection
import sys,json


def start(mode):
    c=HTTPConnection("127.0.0.1",18613,timeout=3)
    try:
        c.request("GET","/status",headers={"X-OmniStereo":"osc9-v11"})
        r=c.getresponse()
        if r.status!=200 or "live" not in json.loads(r.read(1048576)):
            raise RuntimeError("unexpected workstation")
    except (OSError,RuntimeError,ValueError) as e:
        raise SystemExit("请先启动 Open_Metric_Station.cmd，再重新打开此窗口。") from e
    finally:c.close()
    if mode in ("eyes","floor"):
        from live_eyes import main
        main(floor_guide=mode=="floor")
    elif mode=="model":
        from live_fit import build
        build()
    else:raise SystemExit("mode must be eyes, floor or model")


if __name__=="__main__":start(*sys.argv[1:])
