"""Post-run accounting. Never counts a late joint or a post-retirement overlay."""

from pathlib import Path
import json
import sys

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE.parent / 'early_review')]
import completions
from completions import require


def receipt(report):
    audit = completions.audit(report)
    require(audit == report['receipts'] and report['comparison']['identical'] and
            report['comparison']['same_plan'] and report['comparison']['selection'],
            'changed_acceptance')
    j = report['journal']
    book = j['book']
    events = report['hands_free']['session']['events']
    require(len(events) == len(report['audit']) == len(book['visits']) == 3 and
            not book['abort'] and book['joint']['plan'] == report['frozen'], 'visit_count')
    require(len(j['wire_s']) == len(j['track_done']) == 605, 'missing_timestamps')
    tx = book.get('process', {}).get('transactions')
    if report['host'].get('isolated'):
        require(book['reviewer'] == 'fast_seal' and tx and
                [(r['op'], r['ticket']) for r in tx] ==
                [('add',1),('add',2),('add',3),('solve',4)], 'child_steps')
    total = audit['complete']
    end = [max(t, s[1]) for t, s in zip(j['posted_s'], j['track_done'], strict=True)]
    late = set(total['late'])
    order = [(seq, gen) for seq, mode, gen in report['timeline']]
    period = report['playback']['pipeline']['period_s']
    data = []
    for index, (e, row, visit) in enumerate(zip(events, report['audit'], book['visits'], strict=True)):
        enter = e['seal']
        exit_ = e['retired']
        require(enter < exit_ <= 605 and e['generation'] == index + 1 and
                e['first'] == visit['first'] == row['first'] and
                visit['released_s'] <= row['start'] <= visit['start_s'] <=
                visit['end_s'] <= row['ready'], 'bad_burst_clock')
        if tx:
            event = tx[index]
            require(row['start'] <= event['begin_s'] <= event['sent_s'] <=
                    event['opened_s'] <= event['detached_s'] <= visit['start_s'] <=
                    visit['end_s'] <= event['ready_s'] <= event['received_s'] <= row['ready'],
                    'clock_domains')
        allowed = [k for k in audit['single_or_linked']['ids'] if enter < k < exit_]
        for k in allowed:
            require(order[k-1] == (k, index+1) and end[k-1] >= row['ready'], 'stale_overlay')
        data.append(dict(visit=index+1, released=enter, withdrawn=exit_,
                         fit_ms=round(1000*(row['ready']-visit['released_s']), 2),
                         budget_ms=round((exit_-enter)*period*1000, 2),
                         late_after_release=sum(enter < k < exit_ for k in late),
                         visible=len(allowed), first=allowed[0] if allowed else None,
                         last=allowed[-1] if allowed else None))
    require(sum(v['visible'] for v in data) == audit['single_or_linked']['count'],
            'visible_outside_window')
    if tx:
        solve = tx[-1]
        gate = book['joint']
        require(tx[2]['received_s'] <= solve['begin_s'] <= solve['sent_s'] <=
                solve['opened_s'] <= gate['start_s'] <= gate['end_s'] <=
                solve['ready_s'] <= solve['received_s'] <= report['audit'][-1]['ready'],
                'solver_clock')
    return dict(physically_displayed=False, synthetic=True, windows=data,
                timely=total['on_time'], hz=round(total['on_time_hz'], 3),
                min_ten=total['worst_10s']['count'], passed=audit['target_reached'],
                joint=audit['linked']['count'])


if __name__ == '__main__':
    sys.path.insert(0, str(HERE.parent / 'in_motion'))
    from ledger import frozen, output, path
    label, digest = sys.argv[1:]
    print(json.dumps(receipt(frozen(path(output(label),'live.json'),digest)),
                     allow_nan=False, sort_keys=True))
