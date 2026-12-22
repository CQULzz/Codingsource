"""Verify the v131 Path on its actual map, then test later readback intersection separately."""
import csv
from math import dist, cos, sin, hypot, pi
import numpy as np
from draw import WS, OUT, require
from door_run import aligned

REVIEW=WS/'evidence/garage/long_navigation_review_01'


def separate(cell,x,y,yaw,a,b):
    # Four separating axes of a closed 4 cm cell and a rotated rectangular envelope.
    dx=cell[0]*.04-x;dy=cell[1]*.04-y;c=cos(yaw);s=sin(yaw)
    h=.02*(abs(c)+abs(s))
    return max(abs(dx)-.02-a*abs(c)-b*abs(s),abs(dy)-.02-a*abs(s)-b*abs(c),
               abs(c*dx+s*dy)-a-h,abs(c*dy-s*dx)-b-h)


def check_focus(p,m,frames,sweeps,focus,r,load,hashfile,write):
    a,cx,cy,driven,direct,o=focus
    cur=frames[130];path=cur['path_xyyaw'];word=cur['word']
    require(len(path)==99 and len(word)==98 and len(r['connectors'])==4 and not r['intermediate']
            and r['status']=='verified' and r['prior_gates']==r['swept_prior_cells']==0,'v131 Path')
    # v131 is exactly on the lattice. Recover each signed primitive from CDR independently.
    plan=set();readers=set();pivot=[]
    for start,end,op in zip(path[:-1],path[1:],word,strict=True):
        x,y,t=start;i=round(x/.04);j=round(y/.04)
        h=next(k for k,u in enumerate(m.T.TH) if aligned((.04*i,.04*j,u),start))
        u,v,k=m.T.step((i,j,h),op)
        require(aligned((.04*u,.04*v,m.T.TH[k]),end),'primitive transition')
        body,keys,_=m.template(h,op);region={(x+i,y+j) for x,y in body}
        if op in '+-':pivot.append(region)
        plan.update(region);readers.update((x+i,y+j,k,z) for x,y,k,z in keys)
    require(len(plan)==r['swept_support_cells']==2693 and len(readers)==r['directional_gates']==148,'Path geometry')
    def local(x,y):
        u,v=x-cx+120,y-cy+120
        require(0<=u<241 and 0<=v<241,'outside v131 HT')
        return u,v
    scores=[]
    for x,y,k,z in sorted(readers):
        val=float(a['s'+str(k)][local(x,y)])
        require(val>=z/100 and direct[x+o,y+o],'v131 directional support')
        scores.append([x,y,k,z,val])
    before={q for q in plan if driven[q[0]+o,q[1]+o]}
    require(all(direct[x+o,y+o] and a['me'][local(x,y)] and
             hypot(max(abs(x)*.04-.02,0),max(abs(y)*.04-.02,0))>3 for x,y in plan),'v131 support')
    new=plan-before; fresh={q for q in plan if a['fresh'][local(*q)]}
    # Never update v131 evidence from later reports. Only the hit times below look ahead.
    hits=[];v=131
    for q in path:
        while v<=234 and not aligned(q,frames[v-1]['pose']):v+=1
        require(v<=234,'missing original pose');hits.append(v);v+=1
    require(hits[0]==131 and hits[-1]==234 and all(f['mode']=='reverse' or f['mode']=='right'
            for f in frames[130:233]),'executed phases')
    entered={};ends={};actual=set()
    for v in range(132,235):
        actual.update(sweeps[v-1])
        for q in new&sweeps[v-1]:entered.setdefault(q,v)
        for q in new&m.measured_sweep(None,frames[v-1]['pose']):ends.setdefault(q,v)
    gap=plan-actual;transit=set(entered)-set(ends)
    require(actual<=plan and len(gap)==7 and len(transit)==6 and len(ends)==2169 and
            gap<=set.union(*pivot) and not before&gap,'conservative envelope')
    # Certify the 13 borderline cells using the two straight translations and the
    # entire in-place arc. Midpoint expansion encloses the subarc in both axes.
    poses=[frames[x-1]['pose'] for x in (131,203,210,234)]
    a0,b0=.485,.37;segments=2048;step=-pi/4/segments
    pad=2*hypot(a0,b0)*sin(abs(step)/4)+1.e-12
    require(all(aligned(z,q) for z,q in zip(poses,[[-3.84,1.92,0],[-6.72,1.92,0],
              [-6.72,1.92,-pi/4],[-7.68,2.88,-pi/4]],strict=True)) and
            all(f['mode']=='right' and dist(f['pose'][:2],poses[1][:2])<1e-9 for f in frames[202:209])
            and all(f['mode']=='reverse' for f in frames[130:202]+frames[209:233]),'pivot and straights')
    tests=[]
    for q in sorted(gap|transit):
        straight=min(separate(q,(x[0]+y[0])/2,(x[1]+y[1])/2,x[2],a0+dist(x[:2],y[:2])/2,b0)
                     for x,y in ((poses[0],poses[1]),(poses[2],poses[3])))
        def arc(d):
            return min(separate(q,*poses[1][:2],(k+.5)*step,a0+d,b0+d) for k in range(segments))
        low=min(straight,arc(pad));witness=min(straight,arc(0))
        require((q in gap and low>0) or (q in transit and witness<0),'ambiguous continuous intersection')
        tests.append(dict(cell=q,separated=q in gap,lower_m=low,witness_m=witness,
                          primitive_index=[j for j,g in enumerate(pivot,1) if q in g]))
    arch=REVIEW/'verified';supported=load(arch/'summary.json')['first_plan']
    check=load(REVIEW/'continuous.json');origin=load(arch/'v131_path.json')
    require(all(hashfile(arch/k)==v for k,v in check['input_sha256'].items()) and
            sorted(gap)==list(map(tuple,check['plan_only'])) and not check['undecided'] and
            len(entered)==supported['novel_hit'] and len(new)==supported['measured_undriven'] and
            origin['path_cdr_sha256']==cur['path'] and origin['word']==word and
            scores==origin['directional_reads_xy_k_threshold_percent_score'] and
            all(h==s['hit_v'] and aligned(q,s['xyyaw']) for h,q,s in zip(hits,path,origin['samples'],strict=True)),
            'independent Path review')
    cells=[[x,y,1,int((x,y) in fresh),int((x,y) in before),entered.get((x,y)),ends.get((x,y))] for x,y in sorted(plan)]
    with (arch/'v131_cells.csv').open() as f:
        rows=list(csv.reader(f));columns=rows[0]
        require(cells==[[int(s) if s else None for s in row] for row in rows[1:]],'all 2693 cell rows')
    glob={q['stamp_ns']//100000000:q for q in load(p/'audit.jsonl') if q['topic']=='global_path'}
    nodes=[131]+[v for v in range(132,235) if glob[v]['poses']!=glob[v-1]['poses']]
    require(nodes==[131,155,179,203,234] and all(x in hits for x in nodes),'node timing')
    for v in range(131,235):
        seq=[frames[v-1]['pose']]+[frames[j-1]['pose'] for j in nodes if j>v]
        g=glob[v]
        require(g['poses']==len(seq) and abs(sum(dist(x[:2],y[:2]) for x,y in zip(seq,seq[1:]))-g['length_xy_m'])<1.e-8
                and aligned(seq[0],[*g['start'][:2],g['start_yaw']]) and
                aligned(seq[-1],[*g['end'][:2],g['end_yaw']]),'global summary')
    legs=[]
    for u,v,leg in zip(nodes[:-1],nodes[1:],supported['legs'],strict=True):
        count=sum(u<j<=v for j in entered.values())
        require(count==leg['actual_first_entries'] and (u,v)==(leg['source'],leg['end']),'leg first hits')
        legs.append(dict(start=u,end=v,first_entries=count,steps=v-u,metres=sum(abs(f['command'][0]) for f in frames[u-1:v-1])))
    out=dict(arm='baseline',version=131,source_path_sha256=cur['path'],sample_hits=hits,
         nodes_inferred_from_global_summaries=nodes,legs=legs,columns=columns,cells=cells,tests=tests,
         heading_gates=scores,margin=min(x[4]-x[3]/100 for x in scores),measured=len(plan),fresh=len(fresh),
         previous=len(before),untraversed=len(new),later_swept=len(entered),at_endpoint=len(ends),
         turn_only=len(transit),not_swept=len(gap),future_dist_m=sum(x['metres'] for x in legs),
         envelope_m=[.97,.74],arc_subintervals=segments,padding_m=pad,
         interpretation='Frozen v131 closed-cell prior history. Entry times use v132–234 odometry only. '
             'The global route is inferred from counts, lengths and endpoints. Local Path CDR is preserved.')
    write(OUT/'tunnel193_v131.json',out)
