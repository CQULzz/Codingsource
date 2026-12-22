"""CPU-only regression checks against the two actual original 320-frame recordings."""
from pathlib import Path
import json
import pytest

from compare_prefix import compare

DATA = Path(__file__).resolve().parents[2]/'evidence/garage'
DOWN = DATA/'grade10_down_01'
UP = DATA/'grade10_up_01'
pytestmark = pytest.mark.skipif(not all((d/'refusal.json').is_file() for d in (DOWN,UP)),
                                reason='local Garage evidence unavailable')


@pytest.mark.parametrize('folder,exit_frame,choices,channel', [(DOWN,89,5,'s2'),(UP,91,23,'s6')])
def test_identity_of_closed_run(folder,exit_frame,choices,channel):
    report = compare(folder,folder,True,anchor=folder)
    assert report['same_recording'] and report['identical_inputs_through_reference']
    assert all(r['identical_initial_frames']==320 and not r['differences_through_reference']
               for r in report['comparison'].values())
    output = report['candidate']
    assert output['first_whole_prism_outside_start_v']==exit_frame
    assert output['first_whole_sweep_outside_start_end_v']==exit_frame+1
    assert output['actions']=={'forward':144,'hold':175}
    assert output['new_prefix_choices']=={'prior_boundary':1,'measured_hub':choices}
    assert output['motions_by_authorizing_source']=={'prior_boundary':20,'measured_hub':124}
    assert output['channel']==channel and len(output['same_reader_indices'])==7
    assert not output['mission'] and output['first_position_beyond_old_stop_v'] is None
    assert output['first_valid_score']=={} and output['first_below_translation_threshold']=={}
    assert len(output['steps'])==319 and output['steps'][143]['action']=='forward'
    assert output['steps'][144]['action']=='hold' and output['steps'][144]['observed_v']==146
    assert output['reference_window'][145]['status']=='edge_budget'
    assert not output['reference_window'][145]['full_ht_retained']
    assert output['proof_backed_probe_choices_with_immediate_movement']==0
    json.dumps(report,allow_nan=False)


def test_opposite_direction_is_not_a_prefix_ablation():
    with pytest.raises(ValueError,match='fixtures or assets differ'):
        compare(DOWN,UP)
