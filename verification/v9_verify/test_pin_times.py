"""Pin audit negatives using a frozen, intentionally NON-releasable board build."""
from check_pin_times import audit,extract,ps,read,V9,text,directory
import re

CASE="live_pds_20261220_165706_324"


def test():
    src=directory(CASE,"live_pds")/"prj_tasks/pnr_1/report_timing/contest_board_v9.rtr"
    route=read(V9/("route_"+CASE+".json"))
    info=audit(CASE)
    assert not info["internal_pass"] and not info["physical_tested"] and not info["external_verified"]
    assert info["unconstrained_ports"]==route["unconstrained_ports"]
    assert info["summary"]==dict(dvp_all_setup_ps=3102,dvp_all_hold_ps=3134,
        video_if_rising_before_ps=3289,video_if_rising_after_ps=5851,
        rgmii_required_delay_above_ps=1608,rgmii_required_delay_below_ps=2413)
    assert info["dvp"]["cam2"]["SLOW"]["all_10"]["setup_pin"]=="cam2_vsync"
    assert info["clocks"]["mac125"]["SLOW"]["latest_pin"]=="txd[1]"
    assert info["dvp"]["cam2"]["SLOW"]["per_port"]["cam2_data[7]"]["setup_ps"]==-102
    raw=text(src)
    for regex,change in ((r"^\s*cam1_pclk\s+cam1_href\s+.*$",r""),(r"(^ *cam2_pclk +cam2_vsync .*)$",r"\1\n\1"),
                         (r"^ *clk_27m +de_out\s+.*$",r""),(r"^ *clk_27m +txctl +.*$",r""),
                         (r"(^ *cam2_pclk +cam2_vsync +3.102 +)\(r\)",r"\1(f)"),
                         (r"(^ *clk_27m +txc +.*SLOW +[.\d]+ +\(f\) +)SLOW",r"\1FAST")):
        altered,n=re.subn(regex,change,raw,count=1,flags=re.M)
        assert n==1
        try:extract(altered,route)
        except (ValueError,KeyError):pass
        else:raise AssertionError(regex)
    print("PASS dual DVP including control, 27 video outputs, DDR data+control, corners, malformed reports")


if __name__=="__main__":test()
