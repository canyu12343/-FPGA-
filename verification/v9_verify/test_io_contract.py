"""Fixed boundary cases for the board signoff worksheet, in ps."""
import math
from io_contract import worst,evaluate

def sample(a,b,c,d,e,f):
    return dict(dvp_all_setup_ps=a,dvp_all_hold_ps=b,video_if_rising_before_ps=c,
                video_if_rising_after_ps=d,rgmii_required_delay_above_ps=e,rgmii_required_delay_below_ps=f)

def main():
    # Synthetic values test the signs independently. No datasheet assumptions.
    env=worst([sample(31,43,72,67,55,97),sample(36,41,88,60,50,95)])
    assert env==sample(36,43,72,60,55,95)
    budget=dict(dvp_before=35,dvp_after=45,hdmi_setup=70,hdmi_hold=55,hdmi_loss=3,
                eth_setup=2,eth_hold=4,eth_delay_min=60,eth_delay_max=91,eth_loss=2)
    assert evaluate(env,budget)==dict(dvp_setup=-1,dvp_hold=2,hdmi_setup=-1,hdmi_hold=2,eth_setup=1,eth_hold=-2)
    for bad in ({},dict(budget,eth_delay_min=92),dict(budget,eth_hold=math.nan),dict(budget,eth_loss=-1),
                dict(budget,hdmi_loss=math.inf),dict(budget,eth_delay_min=True),dict(budget,unknown=1)):
        try:evaluate(env,bad)
        except ValueError:pass
        else:raise AssertionError("nonphysical parameters accepted")
    print("PASS manual signoff interval arithmetic and invalid data")

if __name__=="__main__":main()
