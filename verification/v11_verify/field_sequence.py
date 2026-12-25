"""Local suggestions only. The operator confirms every shot on the form."""
from field_intake import BANDS,GOAL


# First-time inputs are abbreviated to reduce repeated changes on site.
# This never chooses, reads or rates the operator's independent holdout poses.
DEVELOPMENT={
    500:(("X",0),("X",35),("S",0),("S",35)),
    1000:(("M",0),("M",35),("X",35)),
    2000:(("M",35),("L",-35)),
    3000:(("L",35),)
}


def progress(counts,split,tier):
    goal=GOAL[split][BANDS.index(tier)]
    done=counts[split,tier]
    if done>=goal:
        if split=="dev_tune":return "该档开发已满。请换新摆位并切到盲测。"
        return "该档盲测已满。切换距离前请先量新位置。"
    if split=="blind_eval":return f"盲测 {done+1}/{goal}　请独立选新摆位，核实实物与角度。"
    return f"开发 {done+1}/{goal}　拍前核对按钮上的名称和角度。"


def next_view(counts,tier,box,yaw):
    """Return a different suggested setup after a completed development exposure."""
    plan=DEVELOPMENT[tier]
    done=counts["dev_tune",tier]
    if done<=0 or done>=len(plan):return None
    desired=plan[done]
    if tier==500 and done%2==1:
        return (box,0 if yaw else 35)
    if (box,yaw)==desired:
        return (box,0 if yaw else 35)
    return desired
