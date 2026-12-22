"""Boundary checks using the first three already nominated real ports only. No fabricated map."""
from runner import *
from kernel import A,B,C,light
from scout_navigation.connect import spin


def tests():
    safe()
    assert 0<A<C<B and all(T.ns(i,'F')==T.ns(i,'R')==T.ns((i+8)%16,'F') for i in range(16))
    assert all(T.ns(i,'+')==T.ns((i+1)%16,'-') for i in range(16))
    # Supporting linear forms of the free-heading cost polygon in x>=y>=0.
    assert all(max(A*x+(B-2*A)*y,(B-C)*x+(2*C-B)*y)<=T.ns(h,'F')
               for h,(x,y) in enumerate(T.V))
    assert all((T.V[i][0]*T.V[j][1]-T.V[i][1]*T.V[j][0])>0 for i in range(8) for j in range(i+1,8))
    assert all(math.gcd(*xy)==1 for xy in T.V)
    assert all(spin(i,k)<=spin(i,j)+spin(j,k) for i in range(16) for j in range(16) for k in range(16))
    (name,path),(other,path2)=list(pages())[:2]
    m,_,l,d,*_=prepare(path,'full_grid')
    start_state=m.root
    a,b,side=map(tuple,d['ordered'][:3])
    assert a[3] is None
    g=Continuation(l,m.root)
    def do(obj,target,cap=CAP):
        l.checking(cap)
        result=obj.plan(target)
        if result['ok']:
            assert result['end'][:3]==target[:3] and obj.stats['certified']
        return result
    ok=do(g,a)
    initial_charge=l.requests
    assert ok['ok'] and g.best[ok['end']].cursor==-1 and ok['end'] in g.active
    # Test terminal-gear matching without launching an extra search.
    assert g._target((*a[:3],ok['end'][3])).g==ok['ns']
    assert not g._target((*a[:3],-ok['end'][3]))
    assert g._target((*start_state[:3],None)).cursor==4
    again=do(g,a)
    assert again==ok and not g.stats['pops'] and l.requests==len(ok['word'])+3
    cuts=[]
    for cursor in range(4):
        inst=Continuation(l,m.root)
        failed=do(inst,a,2+cursor)
        pause=inst.stats['paused']
        assert failed['status']=='work_budget' and pause['cursor']==cursor and pause['next']==T.CMDS[cursor]
        assert l.not_admitted==1 and inst.remaining==PAGE-1
        assert do(inst,a)==ok
        used=l.requests
        unfinished=inst.best[start_state].cursor<4
        assert (inst.stats['resumes']==0)==unfinished
        assert used+cursor+(4-cursor if unfinished else 0)==initial_charge
        if unfinished:assert inst.best[start_state].cursor==cursor and start_state in inst.active
        cuts.append(dict(cursor=cursor,recovered=True,initial_admitted=2+cursor,resume_admitted=used,still_pending=unfinished))
        inst.close()
    # A different destination after a budget stop must still see the paused root.
    other_inst=Continuation(l,m.root)
    assert do(other_inst,a,3)['status']=='work_budget'
    b_reply=do(other_inst,side)
    assert b_reply['ok'] and other_inst.stats['resumes']==1
    assert do(g,side)['ns']==b_reply['ns']
    assert do(g,a)['ns']==ok['ns']
    stops=[]
    for shifted in (len(ok['word'])+1,1):
        inst=Continuation(l,m.root)
        assert do(inst,a,initial_charge-shifted)['status']=='work_budget'
        assert inst.stats['stopped_phase']=='audit' and not inst.stats['certified'] and l.not_admitted==1
        charged=l.forced
        assert charged==len(ok['word'])+1-shifted and do(inst,a)==ok and not inst.stats['pops']
        stops.append(dict(verified=False,forced_before_cut=charged,repeated_request_success=True))
    pg=Continuation(l,m.root)
    pg.remaining=1
    assert do(pg,a)['status']=='direct_budget' and pg.remaining==0
    assert do(pg,b)['status']=='direct_budget' and not pg.stats['pops']
    def stale():
        try:g._current()
        except ValueError:return True
        return False
    old=m.version
    m.version+=1
    assert stale()
    m.version=old
    m.root=(*start_state[:3],1)
    assert stale()
    m.root=start_state
    m.layer=copy(l)
    assert stale()
    m.layer=l
    assert not stale()
    g.close()
    assert stale() and not g.active and not g.best
    m2,_,l2,d2,*_=prepare(path2,'full_grid')
    z=Continuation(l2,m2.root)
    assert z.remaining==PAGE and len(z.best)==len(z.active)==1 and z.best[z.root].g==0
    safe()
    return dict(ports=[a,b,side],test_chart=name,reset_chart=other,original=initial_charge,mid_action=cuts,
          audit_stops=stops,repeated_target_audited=True,retained_unexpanded=True,closed_label_lookup=True,
          wrong_gear_excluded=True,page_limit_enforced=True,paused_then_changed_target=True,reset_checked=True,
          primitive_axes=True,linear_forms_checked=True,prices=[A,B,C])


if __name__=='__main__':
    r=tests()
    print(json.dumps(r,ensure_ascii=False))
    if sys.argv[1:]==['--save']:
        dump(BASE/'boundary.json',dict(hashes=frozen(),result=r))
