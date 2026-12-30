"""Negative checks at the deadline boundary, with no live data."""
from copy import deepcopy
from unittest import TestCase, main
import review_lane as ledger


def sample():
    p = .024
    dt = [10 + p*i for i in range(605)]
    decision = [t + .005 for t in dt]
    posted = [t + .006 for t in dt]
    done = [(i+1, t+.007) for i, t in enumerate(dt)]
    rows = []
    txn, visits, events, audit = [], [], [], []
    for gen, (seal, retired) in enumerate([(129,186), (320,378), (513,580)],1):
        first = seal-90
        events.append(dict(generation=gen, first=first, seal=seal, retired=retired))
        t = posted[seal-1]
        txn.append(dict(op='add',ticket=gen,begin_s=t+.001,sent_s=t+.002,opened_s=t+.003,
                        detached_s=t+.004,ready_s=t+.105,received_s=t+.106))
        visits.append(dict(first=first,released_s=t,start_s=t+.005,end_s=t+.104))
        audit.append(dict(first=first,start=t+.001,ready=t+.11+(gen==3)*.2))
    t = posted[512]
    txn.append(dict(op='solve',ticket=4,begin_s=t+.107,sent_s=t+.108,opened_s=t+.109,
                    ready_s=t+.304,received_s=t+.305))
    book = dict(visits=visits,process=dict(transactions=txn),abort=None,reviewer='fast_seal',
                joint=dict(start_s=t+.110,end_s=t+.303,plan='paired'))
    for k in range(1,606):
        rows.append([k,k==575,k==575,''])
    data = dict(synthetic=True, physical=False, metric_authorized=False, nominal_hz=1/p,
                comparison=dict(identical=True,selection=True,same_plan=True),frozen='paired',
                playback=dict(pipeline=dict(period_s=p,missed_decisions=[],
                                            through_decision_hz=605/(decision[-1]-10+p))),
                host=dict(isolated=True),hands_free=dict(tracking_error=None,
                                session=dict(events=events)),
                decisions=rows,permitted=[575],joint_permitted=[575],audit=audit,
                timeline=[[k,'held',3] for k in range(1,606)],
                journal=dict(entered_s=10,posted_s=posted,decisions_s=decision,late_posts=[],
                             track_done=done,permits=[[575,1,done[574][1],dt[574]+.010]],
                             wire_s=list(zip(dt,dt)),book=book))
    data['receipts'] = ledger.completions.audit(data)
    return data


class Clock(TestCase):
    def test_on_time(self):
        r = ledger.receipt(sample())
        self.assertEqual((r['timely'],r['joint'],r['passed']), (605,1,True))
        self.assertFalse(r['physically_displayed'])

    def test_tampered(self):
        def touched(data):
            data['journal']['book']['process']['transactions'][2]['begin_s'] = 0
        def late(data):
            data['audit'][-1]['ready'] += 12
        def wrong(data):
            data['timeline'][574][2] = 2
        def hidden(data):
            data['hands_free']['session']['events'][-1]['retired'] = 575
        def changed(data):
            data['receipts']['complete']['on_time_hz'] += 2
        def other(data):
            data['frozen'] = 'other'
        fresh = sample()
        for bug in (touched,late,wrong,hidden,changed,other):
            data=deepcopy(fresh)
            bug(data)
            with self.subTest(bug=bug.__name__), self.assertRaises(ValueError):
                ledger.receipt(data)


if __name__ == '__main__':
    main()
