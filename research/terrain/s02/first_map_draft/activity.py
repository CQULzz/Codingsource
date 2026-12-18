"""Independent offline join of retained map records to matching CUPTI activity.

No CUDA, process control, grant, receipt issuance, HT, or replay. The outer
custodian authenticates originals and module/symbol provenance before calling.
"""
from hashlib import sha256
from math import isfinite
from pathlib import Path
from struct import pack
import json
import runpy

BASE = Path('/mnt/data/lzz/Orin/workspace/build/leader/s02')
DECODE = BASE/'bv-gpu-observer/decode.py'
READER = '08df66a1997b2af5201fb204292c54ca7b80c41dd33425028c9e7f5d2da104fb'
NAMES = ('prepare','drift','ranges','reduce_points','emit_rays','reduce_rays','metadata')
CONTEXT = ('vertical','horizontal','vertical_support','horizontal_support')


def need(ok, reason):
    if not ok:
        raise ValueError('map evidence: '+reason)


def one(values, reason):
    rows = list(values)
    need(len(rows)==1, reason)
    return rows[0]


def sha(data):
    return sha256(data).hexdigest()


def join(*, prefix, custody, layouts, batch, records, uuid, stream_id, symbols):
    """Read the authenticated PREFIX only. No inference about later physical release.

    records are the actual same-call append arguments with their original refs,
    held by the independent owner. symbols maps logical operation to exact CUPTI
    label bytes from independently bound loaded modules, never a substring test.
    stream_id is the externally matched CUPTI id, not a CUDA stream pointer.
    """
    need(DECODE.resolve(strict=True)==DECODE and sha(DECODE.read_bytes())==READER, 'reader')
    d = runpy.run_path(str(DECODE))
    need(type(prefix) is bytes and sha(prefix)==custody['raw_prefix_sha256'], 'prefix')
    rows = d['parse'](prefix,custody,layouts,False)
    dev = one((r for r in rows if r.kind==d['DEV']), 'device count')
    need(dev.x[:3]==(0,8,7) and dev.x[5:7]==(1,0) and any(dev.x[3:5])
         and uuid==custody['uuid'] and
         pack('<QQ',*dev.x[3:5]).hex()==uuid.removeprefix('GPU-').replace('-','').lower(),
         'SM87 UUID')
    ctx = one((r for r in rows if r.kind==d['CTX']), 'context count')
    context = ctx.x[0]
    need(context!=0xffffffff and ctx.x[1]==0 and not ctx.x[3] and type(stream_id) is int
         and stream_id>=0, 'context')
    linked,_ = d['_join'](rows,context,custody['pid'])
    epoch = (batch.generation,0,batch.source,batch.cloud_sha,None)
    need(batch.index==0 and batch.previous_version is None and batch.count>0 and
         len(batch.rows)==40*batch.count and sha(batch.rows)==batch.cloud_sha, 'original rows')
    # The worker has no access to the receiver's journal, original refs or raw channel.
    need(type(records) is tuple and records, 'unavailable originals')
    scope = records[0][0]
    names,events,refs = [],{},set()
    last = 0
    for j,(s,i,seq,label,stamp,info,blob,ref) in enumerate(records):
        need(s==scope and i==0 and seq==j and type(blob) is bytes and ref not in refs
             and 0<last<=stamp if j else s==scope and i==0 and seq==0 and
             type(blob) is bytes and stamp>0, 'record order')
        refs.add(ref)
        last = stamp
        names.append(label)
        events.setdefault(label,[]).append((info,blob,ref))
    frozen,empty,freeze_ref = one(events['freeze.cupy'],'one freeze')
    token,bind,low,stats,groups,stamps,snaps = frozen
    need(not empty and bind[:2]==(scope,epoch) and scope.generation==batch.generation and
         bind[7:]==(batch.previous_state,batch.begin_ns,batch.end_ns,batch.start_pose,
                    batch.end_pose,batch.entity_pose,batch.body_z,batch.start_gear,
                    batch.gear,batch.effective,batch.count,len(batch.rows)) and
         low==(-120,-120) and stats[8]==(0,0) and stats[6]==0 and
         sha(json.dumps(('cupy-map-only',*frozen[1:]),allow_nan=False,ensure_ascii=True,
                        separators=(',',':')).encode())==token, 'wrong first occurrence')
    observed = tuple((info[1],sha(blob),ref) for info,blob,ref in events['layer.cupy'])
    need(observed==snaps and all(info[0]==epoch and info[-1]==sha(blob)
         for info,blob,_ in events['layer.cupy']), 'layer originals')
    layers = tuple(k for k,_,_ in snaps)
    has_context = 'context_negxy' in layers
    need(layers==('elevation_map','normal_map','new_map','observation_stamps','last_bins',
                  'height_xy','variance_xy','valid_xy')+ (('context_negxy',) if has_context else ()),
         'missing original layer')
    need(names==['runtime.cupy','mapper_ready.cupy','timed.cupy','columns.cupy','timed.cupy']+
         ['layer.cupy']*len(layers)+['freeze.cupy']+['trace.cupy']*10, 'capture sequence')
    traces = events['trace.cupy']
    need(tuple(info[2] for info,_,_ in traces)==('xyz_local','noise','cell','flags','world_xy',
         'ray_event','ray_bin','ray_upper','ray_decrement','ray_inflation') and
         all(info[:2]==(epoch,token) for info,_,_ in traces), 'trace group')
    nr = stats[7]
    need(type(nr) is int and 0<=nr<=71*batch.count and len(traces[5][1])==8*nr, 'ray events')
    columns = one(events['columns.cupy'],'single upload')[0]
    need(columns[0]==epoch and tuple(k for k,_ in columns[1])==
         ('storage','xyz','origins','beam','offset_ns','firing_ns','distance'), 'column identity')
    storage = columns[1][0][1]
    ptr = storage[0]
    need(ptr>0 and storage[1:]==('|u1',(batch.count,40),(40,1),0), 'GPU column storage')
    timing = [entry[0] for entry in events['timed.cupy']]
    for info,name in zip(timing,('columns','fusion_context'),strict=True):
        e,pointer,label,a,b,c,elapsed = info
        need(e==epoch and pointer==timing[0][1] and label==name and 0<a<=b<=c and
             isfinite(elapsed) and elapsed>=0, 'event envelope')
    t0,_,t1 = timing[0][3:6]
    a,b,c = timing[1][3:6]
    need(custody['release_ns']<=t0<t1<=a<=b<=c<=last<=rows[-1].ns, 'clock envelope')
    uploads = []
    for r in rows:
        if r.kind!=d['COPY']:
            continue
        cid,runtime,kind,n,start,end,gpu,ct,st,graph,node,_ = r.x
        if not (kind==1 and n==len(batch.rows) and t0<=start<end<=t1):
            continue
        calls = linked(cid,2,runtime)
        if {call.x[7:9] for call in calls}=={(ptr,n)}:
            need(gpu==0 and ct==context and st==stream_id and not graph and not node,
                 'upload context')
            uploads.append(r)
    upload = one(uploads,'original H2D transfer')
    expected = list(NAMES[:5])+(['ranges'] if nr else [])+list(NAMES[5:])
    expected += ['dilation_filter_kernel']+['correlate']*12+['normal_filter_kernel']
    if has_context:
        expected.extend(CONTEXT)
    # CuPy generates elementwise and correlate names at runtime. Bind actual labels
    # by loaded JIT module evidence. A single family may have several specializations.
    by_label = {}
    for name in set(NAMES+CONTEXT+('dilation_filter_kernel','normal_filter_kernel','correlate')):
        labels = symbols.get(name,())
        need((name not in expected or labels) and type(labels) is tuple, 'unbound kernel '+name)
        for label in labels:
            need(type(label) is bytes and label and label not in by_label, 'ambiguous kernel')
            by_label[label] = name
    chosen = []
    for row in rows:
        if row.kind!=d['KERNEL'] or row.label not in by_label:
            continue
        x = row.x
        need(a<=x[1]<x[2]<=c and x[3:6]==(0,context,stream_id) and not any(x[6:8]),
             'kernel context or time')
        calls = linked(x[0],1)
        need(any(a<=call.ns<=b for call in calls), 'launch correlation outside call')
        chosen.append((x[1],x[2],by_label[row.label],row.seq,x[0]))
    chosen.sort()
    need([x[2] for x in chosen]==expected and all(l[1]<=r[0] for l,r in zip(chosen,chosen[1:])),
         'missing, extra or unordered mapper execution')
    barriers = []
    for lower,upper in ((upload.x[5],t1),(chosen[-1][1],c)):
        valid = []
        for r in rows:
            if r.kind==d['SYNC'] and r.x[1]==4 and r.x[4]==context and lower<=r.x[3]<=upper:
                calls = linked(r.x[0],3)
                if r.x[2]>0 and any(v.x[3] in (17,165) for v in calls):
                    valid.append(r.seq)
        need(valid,'no confirmed context synchronization')
        barriers.append(tuple(valid))
    return dict(source=batch.source,cloud=batch.cloud_sha,epoch=epoch,map_token=token,
                freeze_original=freeze_ref,upload_sequence=upload.seq,launches=tuple(chosen),
                sync_sequences=tuple(barriers),device_uuid=uuid,context=context,stream_id=stream_id,
                app_times=tuple(timing),prefix_sha256=sha(prefix),valid_inner_count=len(groups[0]),
                direct_count=len(groups[6]),context_present=has_context,physical_release_proved=False)
