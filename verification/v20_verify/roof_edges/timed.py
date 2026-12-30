"""Experimental 720p recovery policy using the same automatic History transport.

No grading, approval or photo writer. Only one working scene per stop.
The normal core handles independent and linked vetoes without modification.
"""
from argparse import ArgumentParser
from pathlib import Path
import json
import sys
from time import perf_counter

HERE=Path(__file__).resolve().parent
sys.path[:0]=[str(HERE.parent/"movie_live")]
import bridge
import roof_fit as trial
from ledger import ensure, frozen, mr, digest, path, output, save, unchanged
from geometry_v11 import measure
from geometry_v11.v20 import still_fast, stop_change
from geometry_v11.v20.roof_edges.observe import Roof
from geometry_v11.v20.auto_pose.timeline import LAG,CLOSE

seq=trial.seq


class Joined(seq.split.Binocular):
    """Share visibility and stationarity checks, never frames across angles."""
    def start(self):
        try:
            result=super().start()
            self.audit["method"]="planar" if self.audit.get("fallback") else "original"
            return result
        except measure.NUMERIC as exc:
            self.audit["wall_reject"]=str(exc)[:96]
        # A refusal cannot gain evidence by seeing the later LIVE frames.
        record=self.audit["roof"]={}
        result=Roof(self.s,self.first,record).start()
        self.audit["method"]="roof"
        return result


class Engine:
    def __init__(self):
        self.log=[]
        self.freeze_sha=None

    def prepare(self, first, cam):
        note={"fallback":False}
        start=perf_counter()
        shot=still_fast._prepare(first,cam,lambda s:Joined(s,first,note))
        self.log.append(dict(method=note.get("method","none"),ordinary=shot.ordinary,
                             reason=shot.reason,ms=round((perf_counter()-start)*1000.,3),
                             rim=note.get("drift"),roof=note.get("roof",{}).get("drift")))
        return shot

    def freeze(self, visits, *, confirmed, same_support):
        result=still_fast.freeze(visits,confirmed=confirmed,same_support=same_support,ablate=False)
        self.freeze_sha=result.digest
        return result


class Timed(bridge.Bridge):
    def __init__(self, prefix, *, decoder=None):
        if decoder is None:
            decoder=bridge._packed_decoder(prefix)
        super().__init__(prefix,decoder=decoder,pipeline=bridge._pipeline())
        # Configure only this never-started session. Do not redirect other
        # readers or mutate the module used by the original control run.
        ensure(not self.session.log and not self.session.actor.windows,"already_started")
        self.engine=Engine()
        self.session.timeline=stop_change.Timeline(prefix.camera)
        self.session.actor.engine=self.engine
        # A custom preparation takes the unabridged independent review path.
        self.session.fast_still=False


def window(report):
    data=report["playback"]
    p=data["pipeline"]
    ensure(len(report["decisions"])==mr.COUNT,"not_full")
    late=set(p["missed_decisions"])
    good=[i for i in range(1,mr.COUNT+1) if i not in late]
    count=int(bridge.np.ceil(10./bridge.PERIOD))
    # A fixed integer number of scheduled ticks; also give exact 10 s minima.
    times=[(i-1)*bridge.PERIOD for i in good]
    limit=mr.COUNT*bridge.PERIOD-10.
    starts=[0.,limit]+[t+1.e-8 for t in times if t+1.e-8<=limit]
    minimum,edge=min((sum(lo<=t<lo+10. for t in times),lo) for lo in starts)
    return dict(due=mr.COUNT,on_time=len(good),at_most_10s_ticks=count,
                timely_decisions_hz=p["through_decision_hz"]*len(good)/mr.COUNT,
                worst_10s=minimum,window_start_s=edge,unit="scheduled_decisions_not_display")


def run(initial,ready,name,prediction,seal):
    ensure(sys.dont_write_bytecode and "movie_stage" not in sys.modules,"isolation")
    seq.room()
    suite="movie_a"
    folder=mr.root(suite)
    shards=tuple(digest(mr.scope(folder,i)[0]) for i in range(len(mr.SHARDS)))
    versions=dict(bridge.versions(False,True),**trial.versions())
    versions.update(bridge.ledger.versions(Path(__file__)))
    prefix=bridge.preflight(suite,initial,shards,ready)
    driver=Timed(prefix)
    result=driver.replay()
    result.update(driver.decoder.summary())
    result["per_stop"]=seq.hd._plain(driver.engine.log)
    result["frozen"]=driver.engine.freeze_sha
    result["window"]=window(result)
    ensure("movie_stage" not in sys.modules,"unexpected_grading")
    # No information from a past prediction is available to the controller.
    reference=frozen(path(output(prediction),"counterfactual.json"),seal)
    ensure(reference["source"]==ready,"different_movie")
    unchanged(reference["versions"])
    result["same_frozen_geometry"]=(driver.engine.freeze_sha is not None and
                          driver.engine.freeze_sha==reference["arms"]["rescue"]["review"]["detail"]["frozen"])
    result["prediction_reference"]=seal
    ensure(bridge._initial(suite)==initial and digest(mr.scope(folder,None)[0])==ready,
           "changed_origin")
    ensure(all(digest(mr.scope(folder,i)[0])==h for i,h in enumerate(shards)),"changed_shards")
    unchanged(versions)
    result.update(versions=versions,decoder=bridge.PIPELINE,experiment="front_then_roof",
                  shape_reference="sha_only_after_replay",peak_mib=seq.room())
    receipt=save(output(name,create=True),"live.json",result)
    print("LIVE",name,receipt)
    print(result["window"],"consistent",result["same_frozen_geometry"],"peak",result["peak_mib"])
    print("STOPS",result["per_stop"])
    print("PERMITS",len(result["playback"]["permitted_by_deadline"]),
          len(result["playback"]["joint_by_deadline"]),result["joint_reason"])


if __name__=="__main__":
    parser=ArgumentParser()
    for key in ("initial","ready","name","prediction","seal"):
        parser.add_argument(key)
    run(**vars(parser.parse_args()))
