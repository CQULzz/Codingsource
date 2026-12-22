"""Exact per-state dominance on a fixed position string, without a second route search."""
from collections import Counter, defaultdict
from scout_navigation import lattice as T
from scout_navigation.connect import turns, hit, quote
from scout_navigation.terrain import pose
from ..post_smooth.locked import compact, sha


def fixed_dp(layer, root, target, xy, frozen_sha, audit):
    """Evaluate only until the minimum valid incoming label for each destination is known."""
    assert isinstance(xy,tuple) and sha(compact(xy))==frozen_sha
    assert root[:2]==xy[0] and target[:2]==xy[-1]
    pose(root)
    pose(target,goal=True)
    layer.current()
    audit.update(layers=[],denials=[],candidates=0,passed_labels=0,skipped=0,certificates=[],
                 skipped_atomic_upper=0,checked_candidates=0)
    best = {root:(0,'')}
    for index in range(1,len(xy)+1):
        last = index == len(xy)
        a,b = xy[index-1],xy[-1] if last else xy[index]
        if last:
            options = [(target[2],'')]
        else:
            dx,dy = b[0]-a[0],b[1]-a[1]
            h = T.V.index((dx,dy))
            options = [(h,'F'),((h+8)%16,'R')]
        row = dict(step=index,source=a,to=b,terminal=last,previous=len(best),
                   first_denial=len(audit['denials']))
        audit['layers'].append(row)
        offers = defaultdict(list)
        for u,(price,prefix) in sorted(best.items()):
            assert u[:2]==a
            for heading,drive in options:
                gear = 1 if drive=='F' else -1 if drive=='R' else u[3]
                endpoint = (*b,heading,gear)
                for rotation in turns(u[2],heading):
                    word = rotation+drive
                    key = price+quote(u,word),prefix+word
                    offers[endpoint].append((key,u,word))
                    audit['candidates'] += 1
        selected = {}
        for v,group in sorted(offers.items()):
            group.sort()
            for number,(key,u,word) in enumerate(group):
                audit['checked_candidates'] += 1
                state = u
                for j,cmd in enumerate(word+('S' if last else '')):
                    reason,k,_ = layer.check(state,cmd)
                    if reason!='ok':
                        audit['denials'].append(dict(step=index,start=u,move=word,at=state,atom=j,
                                                     cmd=cmd,reason=reason,key=k))
                        break
                    if cmd!='S':
                        state = T.next_state(state,cmd)
                else:
                    assert state==v
                    if last and not hit(v,target):
                        audit['denials'].append(dict(step=index,start=u,move=word,at=v,atom=len(word),
                                                     cmd='S',reason='terminal_gear',key=target[3]))
                        continue
                    selected[v] = key
                    audit['passed_labels'] += 1
                    # The rejected and dominated alternatives are distinct. Never claim an
                    # untested alternative failed a gate. The next layer sees only (v,key).
                    dominated = group[number+1:]
                    if dominated:
                        assert all(other>=key for other,_,_ in dominated)
                        audit['skipped'] += len(dominated)
                        audit['skipped_atomic_upper'] += sum(len(w)+int(last) for _,_,w in dominated)
                        audit['certificates'].append(dict(step=index,to=v,winner=key,skipped=dominated))
                    break
        row.update(labels=[(v,g) for v,(g,_) in sorted(selected.items())],
                   denials=len(audit['denials'])-row['first_denial'])
        if not selected:
            audit['exhausted']=index
            break
        best=selected
    audit['reasons']=dict(Counter(d['reason'] for d in audit['denials']))
    assert audit['checked_candidates']==len(audit['denials'])+audit['passed_labels']
    assert audit['candidates']==audit['checked_candidates']+audit['skipped']
    if 'exhausted' in audit:
        return None
    g,word,end = min((g,w,v) for v,(g,w) in best.items())
    traced = [root[:2]]
    v=root
    for c in word:
        v=T.next_state(v,c)
        if c in 'FR':
            traced.append(v[:2])
    assert tuple(traced)==xy and v==end and hit(v,target) and sha(compact(traced))==frozen_sha
    return dict(word=word,start=root,end=end,ns=g,reproduced_xy_sha256=frozen_sha)
