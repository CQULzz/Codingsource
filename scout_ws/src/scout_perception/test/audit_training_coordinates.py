"""Bind local archival sources, weights and nominal coordinate equations. No inference."""
import ast
from hashlib import sha256
import json
from math import cos, sin, pi, sqrt, hypot
from pathlib import Path
from subprocess import check_output

from scout_navigation import lattice as T
from scout_perception.runtime import RAW, WEIGHTS
from scout_perception.upstream import BRIDGE, MODEL, PINS, WEIGHT

ROOT=RAW/'.codex/worktrees/explore-goal-4978ff115e/HT_Explo/build/ht_direction_audit_QcG2H1fR'
CHECKOUT=ROOT/'ht_trans.git'
M=ROOT/'ht_tra_classification_scout_mapping'
C=ROOT/'ht_tra_classification_scout'
RELEASE=RAW/'ele_scout_kit_github_20260827/src/ht_traversability_ros2'
REVIEW=RAW/'HT_Explo_review'
COLLECT=RAW/'mtramap-scout-ht-collector'
CURRENT=Path('src/scout_perception/scout_perception')
T119=Path('../upstream/Codingsource/research/terrain/s02/t119/contract119.py')
GIT='7a95976589ad8e4d45d5f3d6b4924dbd9d9a43b6'


def git(*args):
    return check_output(['git','--git-dir='+str(CHECKOUT),*args])


def require(ok,reason):
    if not ok:
        raise ValueError(reason)


def audit():
    require(git('rev-parse','HEAD').strip().decode()==GIT,'unexpected training archive')
    ledger={}
    def pin(key,path,lines,expected=None):
        b=path.read_bytes()
        digest=sha256(b).hexdigest()
        row=dict(file=str(path.resolve()),sha256=digest,evidence_lines=lines)
        if path.is_relative_to(ROOT):
            blob=git('show',GIT+':'+str(path.relative_to(ROOT)))
            require(blob==b,'local training file differs from Git blob '+str(path))
            row['git_verified']=True
        if expected:
            require(expected==digest,'wrong model or context')
        ledger[key]=row
        return b
    pin('collector',COLLECT/'ros_ws/src/original_scout_sim/scripts/collector_original_adapted.py',
        ['224-238','248-251','277-278','345','516-525'])
    pin('converter_constants',COLLECT/'tools/convert_labels.py',['64-73'])
    label='txt_annotation_frontcar_repeatdata_teacher_elefilesave_multiprocess_plane_onelabel_returntime_new.py'
    pin('mapping_converter',M/label,['29-36','54-71','318-319','392-430','602-675','836-875'])
    pin('converter_snapshot',COLLECT/'provenance/c0f0585_converter_original.py',
        ['609-624','646-675','836-875'])
    pin('mapping_loader',M/'utils/dataloader.py',['1285-1288','1307-1326','1347-1355','1390-1431','1488-1507'])
    pin('other_loader',C/'utils/dataloader.py',['1122-1126','1144-1164','1184-1192','1227-1268'])
    pin('mapping_loss',M/'utils/utils_fit.py',['385-465'])
    pin('mapping_student',M/'student_model.py',['35-98'])
    pin('mapping_weight',M/'model/student_best_epoch_weights.pth',[],WEIGHT)
    pin('runtime_weight',WEIGHTS,[],WEIGHT)
    pin('separate_reproduction',ROOT/'original_scout/mini_25_training/protocol.json',['student.definition_note'])
    pin('ros_config',RELEASE/'config/ht_real_car.yaml',['12-33'])
    pin('ros_validity',RELEASE/'ht_traversability_ros2/node.py',['222-223'])
    pin('ros_context',RELEASE/'ht_traversability_ros2/core.py',['18-61'])
    pin('mapping_record',REVIEW/'src/ht_scout_bridge/config/direction_validation.yaml',['1-10'])
    pin('prior_configuration_gate',REVIEW/'src/tare_planner/src/ht_cost/ht_cost_map.cpp',['537-554'])
    pin('review_interpretation',REVIEW/'docs/real_vehicle/evidence/HT_DIRECTION_TRACE_0574439.md',['7-31','44-50'])
    pin('cuda_validity',RAW/BRIDGE/'cuda_ht_context.py',['10-43'],PINS[BRIDGE+'cuda_ht_context.py'])
    pin('network',RAW/BRIDGE/'model.py',['50-112'],MODEL)
    pin('current_pipeline',CURRENT/'gpu.py',['121-201'])
    pin('current_wire',CURRENT/'messages.py',['22-51'])
    pin('current_geometry',Path('src/scout_navigation/scout_navigation/motion.py'),['43-89'])
    pin('current_lattice',Path('src/scout_navigation/scout_navigation/lattice.py'),['4-11'])
    t119=pin('upstream_contract',T119,['12-17','43-64'])
    off,=[ast.literal_eval(t.value) for t in ast.parse(t119).body if isinstance(t,ast.Assign)
          and isinstance(t.targets[0],ast.Name) and t.targets[0].id=='OFF']
    require(off==T.OFF,'front readers diverged')
    length=.925
    front=length/2
    goal=.04*sqrt(2)
    teacher_from_front=-front+(.16-.04-.035)/2
    teacher=front+teacher_from_front
    teacher_to_student=.02-teacher_from_front
    student=teacher+teacher_to_student
    calculated=front+goal/2
    rows=[]
    for k,(rx,ry) in enumerate(T.OFF):
        c,s=cos(k*pi/4),sin(k*pi/4)
        def cells(length,res=.04):
            return (round(length*c/res),round(length*s/res))
        require(cells(calculated)==cells(student)==(rx,ry),'nominal discretisation')
        rows.append(dict(k=k,yaw_deg=k*45,world_unit=[round(c,8),round(s,8)],
            published_array_offset=[-rx,-ry],current_and_t119_world_offset=[rx,ry],
            rounded_label_calculation=cells(calculated),rounded_loader_nominal=cells(student),
            teacher_to_student_pixel_xy=cells(teacher_to_student),
            rounded_body_to_teacher_world=cells(teacher),
            composed_rounding_example=[u+v for u,v in zip(cells(teacher),cells(teacher_to_student))],
            effective_current_radius_m=hypot(rx,ry)*T.S,
            current_minus_loader_nominal_m=hypot(rx,ry)*T.S-student,
            current_minus_converter_nominal_m=hypot(rx,ry)*T.S-calculated))
    return dict(training_code_commit=GIT,files=ledger,geometry_flat_m=dict(
        front=front,goal=goal,converter_student_position=calculated,
        converter_teacher_relative_to_front=teacher_from_front,teacher_relative_to_body=teacher,
        written_coordinate='Teacher integer pixel, not the converter student position',
        mapping_teacher_to_student=teacher_to_student,mapping_extra_beyond_front=.02,
        mapping_student_nominal=student,mapping_pixel_m=20.52/513,other_loader_pixel_m=21/513),
        scope='Nominal level-body positions. The training converter truncates world-to-pixel coordinates, '
              'the mapping loader then rounds the teacher-to-student shift. Integer origin phase, pitch and '
              'warping prevent exact pointwise equivalence. Composed rounding is illustrative only.',
        ambiguity='Non-mapping loader has a different map width and sign on image Y. No execution manifest '
                  'uniquely binds these training-loader choices to the frozen logits. Reverse and turning labels unavailable.',
        evidence='Positive forward motion with initially sampled body yaw. Student channel k is an oriented '
                 'teacher patch at the input reference plus k*45 deg, with no gear feature. The validity gate '
                 'uses the published upstream inference context and is not a training label.',
        offsets=rows)


if __name__=='__main__':
    print(json.dumps(audit(),indent=2,allow_nan=False))
