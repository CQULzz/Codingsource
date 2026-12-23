"""Check separate retained-page sparse re-queries against the actual receipt
trace. No search, propagation, substitutions or unarchived inputs."""
import csv,json,math
from statistics import median
from plot_common import E,HERE,check,digest,need
src=E/'garage/return_sparse_reask_01'
def run():
    check(src/'SHA256SUMS','a4667d52bbb493174b6e34891d7f7656cde79e3543df30b501138dd14c19fade')
    timeline=src/'report01/timeline.csv'
    rows=[q for q in csv.DictReader(timeline.open()) if q['role']=='retained']
    matched=json.loads((HERE/'detour_connect.json').read_bytes())['rows']
    frames=json.loads((HERE/'detour_data.json').read_bytes())['new_frames']
    need([int(q['v']) for q in rows]==list(range(411,482)),'closed window')
    checks=[]
    for v,q in enumerate(rows,411):
        r=frames[v-301];h=matched[v-380]
        actual=list(map(float,(q['real_ds'],q['real_da'])))
        need(q['real_calls']==h['searches']=='0' and h['kind']==q['real_kind']=='prefix_retained' and
            r['status']=='revalidated' and math.dist(actual,r['command'])<1e-8 and
            math.dist([float(q[s]) for s in ('x','y','yaw')],r['pose'])<1e-7 and
            h['current_connected']==q['graph'] and h['current_direct']==q['graph_direct'],'actual at v'+str(v))
        yes=q['passes']=='True';need(yes==(v>=455) and q['signed']==q['passes'],'isolated result')
        if yes:
            alternative=[float(q[s]) for s in ('ds','da')]
            need(q['step_direct']=='True' and q['strict']=='False' and q['word_equal_real']=='False' and
                 any(int(q[s]) for s in ('body_prior','reader_prior','score_prior')) and
                 (math.dist(actual,alternative)<1e-8)==(q['step_equal_real']=='True'),'frozen alternative')
        else:
            need(q['status']=='no_candidate' and not int(q['connected']) and not int(q['hybrid_calls']),'negative')
        checks.append(dict(v=v,actual=actual,full_permitted=bool(int(q['graph'])),
            strict_graph=q['graph_direct']=='1',independent_pass=yes,
            alternate=alternative if yes else None,cpu_s=float(q['query_cpu_s']),wall_s=float(q['query_wall_s'])))
    pos=[q for q in checks if q['independent_pass']]
    need(len(pos)==27 and pos[0]['v']==455 and pos[0]['alternate']==[0,-.12] and
         abs(pos[0]['actual'][0]+.04)<1e-8 and checks[43]['v']==454 and int(rows[43]['astar_pops'])==419 and
         sum(math.dist(q['alternate'],q['actual'])<1.e-8 for q in pos)==10,'first versus realized')
    wall=[q['wall_s'] for q in pos];cpu=median(q['cpu_s'] for q in pos)
    need(min(wall)>.1 and [round(x*1000) for x in [min(wall),max(wall),cpu]]==[192,653,323],'cost')
    out=dict(scope='Independent unexecuted queries at held pages, signed trajectory unchanged.',source=digest(timeline),
             first_full=454,first_sparse=455,first_strict=471,issued=482,unexecuted_positive=27,
             alternate_strict=0,alternate_first_step_direct=27,changed_first_step=17,same_first_step=10,
             cpu_positive_median_s=cpu,wall_positive_s=[min(wall),max(wall)],pages=checks)
    (HERE/'detour_reask.json').write_text(json.dumps(out,separators=(',',':'))+'\n')
    print({k:v for k,v in out.items() if k!='pages'})
if __name__=='__main__':run()
