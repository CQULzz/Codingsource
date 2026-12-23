"""Read only the signed 08/09 displays and October frames 1–41. No ROS imports.
The gallery uses original PNG bytes and one shared browser viewport, never redrawn plans.
"""
import hashlib
import io
import json
import math
import re
import struct
from pathlib import Path
from html.parser import HTMLParser
from PIL import Image

ROOT = Path(__file__).resolve().parents[3]
BASE = Path('/mnt/data/scout_research_20261219')
HERE = Path(__file__).resolve().parent
OUT = ROOT / 'evidence/visual/goal09'
MAP_NS = 1793178056064023972
PINS = {
    '09': ('5a6b3887dfb7d4585ced85abbff6682c0aba77c1e210d913414427d1ee9ed9b7',
           '7ca698500987ea4188d9f77ef8ec2c51285ec197eda54002fa097e8564d64cb6'),
    '08': ('4d19efd3c3b9e8fb351a11a63e765fe0dde0bc1250b91fbc411a178cfcc27c1b',
           '564908ecc82ec8c840bfad68c4dd00a7493eab144f9982287df5c41903baf255'),
}
SEAL = '1c06bd8b42f1e7ac20c89155ad5744cbe6a084df98b3f029672e5a7f4425602d'
POINTS = {'09': [799,430,719,470], '08': [795,432,715,472]}
EXPECTED_REQ = {'09': 1798010602493531882, '08': 1798009337342471099}


def sha(data):
    return hashlib.sha256(data).hexdigest()


def checked(path, digest):
    raw = path.read_bytes()
    assert sha(raw) == digest, path
    return raw


def header(raw, at):
    sec, ns, size = struct.unpack_from('<iII', raw, at)
    assert ns < 10**9 and size == 4 and raw[at+12:at+16] == b'map\0'
    return sec*10**9 + ns


def pose(raw, at):
    x,y,z,a,b,c,d = struct.unpack_from('<7d', raw, at)
    assert abs(a*a + b*b + c*c + d*d - 1) < 1e-5
    return [x, y, math.atan2(2*(d*c+a*b), 1-2*(b*b+c*c))]


def path_cdr(raw):
    # This recording uses CDR LE, map strings of length 4 and aligned PoseStamped arrays.
    assert raw[:4] == b'\0\1\0\0' and header(raw, 4) == MAP_NS
    n, = struct.unpack_from('<I', raw, 20)
    assert n > 0 and len(raw) == 28+72*n
    points = []
    for i in range(n):
        offset = 24 if i == 0 else 28+72*i
        assert header(raw, offset) == MAP_NS
        points.append(pose(raw, 44+72*i))
    return points


def compare_frames(track, src):
    base = BASE/'oct86.dnbiagm2'
    sealed = json.loads(checked(base/'sealed.json', SEAL))
    rows = checked(base/'frames.jsonl', sealed['sha256']['frames.jsonl']).splitlines()
    errors = []
    assert len(track) == 41
    for i, p in enumerate(track, 1):
        row = json.loads(rows[i-1])
        assert row['frame'] == i
        frame = base/'frames'/f'{i:04d}'
        for key in ('ht','odom'):
            raw = checked(frame/(key+'.cdr'), row['sha256'][key])
        assert raw[:4] == b'\0\1\0\0' and header(raw, 4) == row['ns']
        assert raw[24:39] == b'base_footprint\0'
        errors.append(math.dist(p, pose(raw, 44)))
    assert row['sha256'] == src and row['ns'] == MAP_NS and max(errors) < 1e-7
    return {'pairs': len(track), 'max_xyyaw_norm': max(errors), 'frame41_inputs': src,
            'seal_sha256': SEAL, 'track_xyyaw': track}


def read_run(run, photos):
    relpath = ROOT/'evidence/replay'/('private_release_'+run)
    rp, sp = PINS[run]
    release, = json.loads(checked(relpath/f'goal{run}_release_01.json', rp))['releases']
    review = json.loads(checked(relpath/'review_01/summary_01.json', sp))
    base = BASE/('review02_private_goal_'+run)
    assert Path(review['archive']) == base and release['tag'] == base.name
    assert release['verified_free'] and review['verified_free'] and len(set(release['pids'])) == 8
    manifest = review['manifest']

    def binary(file):
        return checked(base/file, manifest[file])

    def load(file):
        return json.loads(binary(file+'.json'))

    result = load('result')
    assert result == release['details']['result'] and result['publisher'] == 'scout_goal_rviz'
    assert result['version'] == 41 and result['map_ns'] == MAP_NS and result['revision'] == 1
    assert result['same_trajectory'] and result['route_ok'] == (run=='09')
    raw = binary('goal.cdr')
    assert len(raw) == 76 and raw[:4] == b'\0\1\0\0' and sha(raw) == result['source_sha']
    assert header(raw, 4) == result['request_ns'] == EXPECTED_REQ[run] == review['request_ns']
    goal = pose(raw, 20)
    assert math.dist(goal, result['goal']) < 1e-10
    assert binary('rviz.log').count(b'Setting goal pose:') == 1
    log = binary('planner.log').decode()
    vs = re.findall(r'\]: v(\d+) t=(\d+) (\w+), (\d+) hubs, (\d+) poses,', log)
    assert [int(x[0]) for x in vs] == list(range(1,42)) + [41]
    assert 'sim_prior=False' in log
    inp = load('input')
    assert inp['frame'] == 41 and inp['ns'] == MAP_NS
    cases = []
    imgs = {}
    for rev, side in enumerate(('before','after')):
        q = load(side)
        status = q['status']
        png = binary(side+'.png')
        assert sha(png) == q['image'] == release['details']['images'][rev]
        assert q['attempts'] == 2
        for attempt in ('001','002'):
            name = 'attempts_'+side+'/'+attempt
            a = load(name)
            assert a['sha'] == manifest[name+'.png'] and a['screen'] == q['screen'] and a['panel'] == q['panel']
        assert a['sha'] == q['image']
        x, y, w, h = q['window']['box']
        assert q['window']['pid'] == inp['rviz'] and inp['rviz'] in release['pids']
        pixels = [k for u,v in inp['points'] for k in (u-x,v-y)]
        assert pixels == [556,40]+POINTS[run]
        image = Image.open(io.BytesIO(png)).convert('RGB')
        assert image.size == (w,h) == (1310,860)
        imgs[side] = image
        photos[run+'_'+side+'.png'] = png
        assert status['version'] == 41 and status['replay_revision'] == rev
        assert status['execution'] == 'idle' and status['prior_cells'] == status['prior_checks'] == 0
        assert status['stamp_ns'] == status['plan_ns'] == status['map_ns'] == MAP_NS
        assert status['target'] == status['requested_goal'] == result[['prior','goal'][rev]]
        assert status['auto_locked'] == (rev == 0)
        assert status['measured_m2'] == 93.6064 and status['measured_cells'] == 58504
        assert vs[40+rev] == ('41',str(MAP_NS),status['status'],'7',str(status['path_poses']))
        assert (status['path_poses'],status['path_m']) == ((19,1.10335) if not rev else ((17,.67911) if run=='09' else (0,0)))
        if status['ok']:
            assert status['status'] == 'verified' and status['prior_gates'] == status['swept_prior_cells'] == 0
            assert status['directional_gates'] == status['scored_gates'] == (42 if not rev else 28)
            assert status['swept_measured_cells'] == status['swept_support_cells'] == (1196 if not rev else 1015)
        else:
            assert run == '08' and rev == 1 and status['status'] == 'unsafe_egress'
            assert status['why'] == ['obstacle',[-28,-129]] and not status['word']
        cases.append(status)

    b,s = cases
    assert s['status'] == result['status'] and s['path_poses'] == result['poses']
    assert s['auto_selection'] == dict(event='manual',enabled=False,old_goal=b['target'],new_goal=s['target'])
    assert s['measured_pose'] == b['measured_pose']
    u,v,tx,ty = pixels[2:]
    cx,cy = s['measured_pose'][:2]
    expected = [cx+(u-829)/65,cy+(412-v)/65,math.atan2(v-ty,tx-u)]
    assert math.dist(goal, expected) < 1e-6
    summary = {'release_sha256': rp, 'review_sha256': sp, 'source_directory': str(base),
               'pids_exited': len(set(release['pids'])), 'goal_cdr_sha256':sha(raw),
               'goal_xyyaw':goal, 'goal_request_ns':str(result['request_ns']), 'map_ns':str(MAP_NS),
               'rviz_pixel_drag':pixels[2:], 'goal_count':1, 'source':inp['source'],
               'initial':b, 'revision1':s, 'same_trajectory_field':result['same_trajectory']}
    if run == '09':
        assert review['source']['head'].startswith('d11f5f5') and review['accepted']
        summary['installation'] = review['source']
        cdr = {}
        for label, h in release['details']['reserialized'].items():
            wire = binary(label+'_reserialized.cdr')
            assert sha(wire) == h
            cdr[label] = path_cdr(wire)
        assert cdr['before_trajectory'] == cdr['after_trajectory']
        assert binary('before_trajectory_reserialized.cdr') == binary('after_trajectory_reserialized.cdr')
        summary['cdr_sha256'] = release['details']['reserialized']
        summary['odometry_check'] = compare_frames(cdr['before_trajectory'], inp['source'])
        for label,t in (('before',b),('after',s)):
            p = cdr[label+'_path']
            assert len(p) == t['path_poses'] == len(review['paths'][label])
            assert all(math.dist(i,j) < 1e-9 for i,j in zip(p,review['paths'][label]))
            assert math.dist(p[0], t['measured_pose'][:3]) < 1e-8 and math.dist(p[-1], t['target']) < 1e-8
            length = sum(math.dist(i[:2],j[:2]) for i,j in zip(p,p[1:]))
            assert round(length,5) == t['path_m']
            summary[label+'_path'] = dict(xyyaw=p, length_m=length)
        first, second = cdr['before_path'], cdr['after_path']
        same = next(i for i,(a,b) in enumerate(zip(first,second)) if a!=b)
        assert same == 14 and s['terminal_word'] == '+F-'
        a,b,c,d = second[13:]
        assert a[:2] == b[:2] and c[:2] == d[:2] and b[2]>a[2] and c[2]==b[2] and d[2]<c[2]
        assert math.dist(a[:2],[-.56,-5.56]) < 1e-9
        length = math.dist(b[:2], c[:2])
        assert abs(length - s['quantization_m']) < 1e-9 and round(length*100,2)==2.30
        assert round(math.dist(s['target'][:2], cases[0]['target'][:2]),5) == .42471
        summary.update(shared_first_poses=same,terminal_translation_m=length)
    else:
        assert not any(k.endswith('_reserialized.cdr') for k in manifest)
        summary['cdr_limit'] = 'No archived Path or trajectory CDR for 08. Use its on-site result and signed states only.'
    return summary, imgs


def verify():
    photos, runs, rgb = {}, {}, {}
    for run in PINS:
        runs[run], rgb[run] = read_run(run, photos)
    old,new = runs['08'],runs['09']
    assert old['source'] == new['source']
    differences = [k for k in old['initial'].keys()|new['initial'].keys() if old['initial'].get(k)!=new['initial'].get(k)]
    assert sorted(differences) == ['map_ms','planner_ms']
    delta = math.dist(old['goal_xyyaw'][:2],new['goal_xyyaw'][:2])
    assert round(delta*100,2) == 6.88
    # Pixel measurements are only a display cross-check. They do not replace the plans.
    roi = (768,408,830,447)
    count = {}
    for k,pics in rgb.items():
        for side,im in pics.items():
            count[k+'_'+side] = sum(im.getpixel((x,y)) == (255,248,225) for y in range(roi[1],roi[3]) for x in range(roi[0],roi[2]))
    assert count == {'09_before':169, '09_after':78,'08_before':169,'08_after':0}
    m,n = rgb['09']['before'],rgb['08']['before']
    diff = sum(m.getpixel((x,y))!=n.getpixel((x,y)) for y in range(68,756) for x in range(373,1285))
    assert diff == 5
    data = dict(runs=runs, images={k:sha(raw) for k,raw in photos.items()}, manual_targets_delta_m=delta,
                initial_viewport_pixels_different=diff, cream_rgb=[255,248,225], sample_box_xyxy_exclusive=roi,
                exact_color_counts=count, viewport_center=[829,412], pixels_per_m=65, execution='idle')
    return photos,data


class Links(HTMLParser):
    def __init__(self):
        super().__init__()
        self.files=set()
    def handle_starttag(self,tag,attrs):
        for k,v in attrs:
            if k in ('src','href') and not v.startswith('#'):
                assert ':' not in v and not v.startswith('/')
                self.files.add(v.split('#')[0])


def main():
    assert __debug__
    photos,data=verify()
    html=(HERE/'goal09.html').read_bytes()
    check=Links()
    check.feed(html.decode())
    assert set(photos)<=check.files and check.files<=set(photos)|{'../index.html','sources.json','README.md'}
    files={**photos,'index.html':html,'README.md':(HERE/'GOAL09.md').read_bytes(),
           'sources.json':(json.dumps(data,ensure_ascii=False,indent=2)+'\n').encode()}
    files['SHA256SUMS']=''.join(f'{sha(b)}  {k}\n' for k,b in sorted(files.items())).encode()
    OUT.mkdir(exist_ok=True)
    for name,raw in files.items():
        file=OUT/name
        assert not file.is_symlink()
        if not file.exists() or file.read_bytes()!=raw:
            file.write_bytes(raw)
    print('41 pairs, 19/17/0 poses, 4 original PNGs, SHA256SUMS',sha(files['SHA256SUMS']))


if __name__=='__main__':
    main()
