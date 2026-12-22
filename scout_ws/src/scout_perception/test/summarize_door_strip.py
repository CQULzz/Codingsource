"""Summarize same-map axis-aligned strip decisions. Never splice edges across map versions."""
from argparse import ArgumentParser
from pathlib import Path
import json
import numpy as np
from audit_door_strip import X, Y, CASES, runs, file_hash, require

# Last centre 409 is the specified goal. Axis motions have centres y -> y+1.
MARKS = {'nose_entry':358, 'center_entry':370, 'middle':382,
         'center_exit':395, 'tail_exit':408, 'final_y':409}


def spans(a):
    return dict(n=int(a.sum()), ranges=runs(a,1), last=bool(a[-1]))


def analyse(path):
    with np.load(path) as data:
        run = data['run'].item()
        require(np.array_equal(X,data['x']) and np.array_equal(Y,data['y']), 'coordinates changed')
        status = data['status']
        bins = data['bins'].tolist()
        far, expired, scores = data['far'], data['expired'], data['scores']
        out = dict(run=run,sha256=file_hash(path),archive=data['archive_sha256'].item(),
                   context_cells_checked=data['checked'].item(),columns=[])
    require(len(status)==CASES[run], 'wrong horizon')
    for side, offset in enumerate((24,0)):
        for xi,x in enumerate(X):
            a = {k:status[:,side,xi,:,i] for i,k in enumerate(bins)}
            current = (a['me']==494) & (a['pass_current']==1)
            body = a['direct']==494
            hist = body & (a['pass_history']==1)
            prefix = np.cumprod(hist,axis=1).sum(1)
            largest = int(prefix.max())
            first = int(np.argmax(prefix)+1) if largest else None
            gates = []
            # Per-reader and per-edge histories kept separately. -1 means an unpublished halo.
            for i in range(offset,offset+53):
                f, e = far[:,xi,i], expired[:,xi,i]
                s = scores[:,side,xi,i]
                finite = s[np.isfinite(s)]
                gates.append(dict(y=i+345, full=spans(f>=0),
                                  min_far=int(f[f>=0].min()) if (f>=0).any() else None,
                                  expired=spans(e>0), valid_context=spans((f>=0)&(f<=260)&(e==0)),
                                  finite=spans(np.isfinite(s)), low=spans(s<.5),
                                  min_max=[float(finite.min()),float(finite.max())] if len(finite) else None))
            edges = []
            for i,y in enumerate(Y):
                reasons = {k:spans(a[k][:,i]>0) for k in bins if k not in ('direct','me')}
                edges.append(dict(y=int(y), support=spans(body[:,i]), all_measured=spans(a['me'][:,i]==494),
                                  current=spans(current[:,i]), history=spans(hist[:,i]), reasons=reasons))
            row = dict(x=int(x), front_k=2+4*side, readers=gates, edges=edges,
                       final_y_edges=runs(hist[-1],357), final_instant_edges=runs(current[-1],357),
                       final_low_edges=runs((a['low_prior'][-1]|a['low_current'][-1])>0,357),
                       final_missing_edges=runs(a['no_score'][-1]>0,357),
                       ever_edges=runs(hist.any(0),357), body_ever=runs(body.any(0),357),
                       body_entire_same_map=spans(body.all(1)), all_edges_same_map=spans(hist.all(1)),
                       prefix_length=largest, first_longest=first, first_gap=int(357+largest) if largest<52 else None,
                       prefix_milestones={label:spans(prefix>=y-357) for label,y in MARKS.items()})
            out['columns'].append(row)
    return out


def summary(folder):
    results = []
    for name in ('sensor01','probe01','detour02'):
        table = analyse(folder/(name+'.npz'))
        terminal = json.loads((folder/(name+'.terminal.json')).read_text())
        local = json.loads((folder/(name+'.local.json')).read_text())
        require(table['archive']==terminal['sha256']==local['archive_sha256'], 'archive changed')
        for h in terminal['headings']:
            r = local['readers'][h['channel']]
            for a,b in [('in_crop','in_map'),('current_finite','finite'),('valid','valid'),('measured','measured')]:
                require(h['reader'][a]['ranges']==r['ranges'][b], 'reader mismatch')
            require(not h['reader']['meets50']['n'] and not r['counts']['pass50'], 'reader passed')
            for action in h['actions'][1:]:
                require(not action['results']['mission_pass']['n'] and not action['results']['current_pass']['n'],
                        'nonzero terminal action passed')
        require(all(not row['all_edges_same_map']['n'] for row in table['columns']), 'complete strip')
        results.append(table)
    return results


if __name__=='__main__':
    parser = ArgumentParser(description=__doc__)
    parser.add_argument('folder',type=Path)
    parser.add_argument('output',type=Path)
    args = parser.parse_args()
    result = summary(args.folder)
    with args.output.open('x') as out:
        json.dump(result,out,allow_nan=False,separators=(',',':'))
    for run in result:
        print(run['run'],run['context_cells_checked'])
        for r in run['columns']:
            print(r['front_k'],r['x'],r['body_entire_same_map']['n'],r['prefix_length'],r['first_longest'],
                  r['final_y_edges'],r['final_low_edges'],r['final_missing_edges'])
