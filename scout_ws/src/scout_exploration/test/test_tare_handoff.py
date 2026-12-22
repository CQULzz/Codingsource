"""Dispatch contract tests. Cases with altered metadata are protocol faults only."""
from dataclasses import replace
from math import pi
import pytest
from tare_handoff import Prefix, handoff, leading_ticks

KEY = (400,54,1)
GOAL = (16.,2.16,.28186)


def sample(v):
    s = v//5*5
    return dict(index=v,source_frame=s,valid_through=s+4,state="new" if s==v else "held",
                goal=GOAL,reset=False)


def old():
    return Prefix(230,230,234,KEY,GOAL,237)


def rule(mode, prefix, v, **changes):
    return handoff(mode,prefix,dict(sample(v),**changes),KEY,tracking=True)


def test_independent_modes():
    assert rule("refresh",old(),235)=="replace"
    assert rule("same_lattice",replace(old(),translated=True),235)=="same_lattice"
    assert handoff("same_lattice",old(),sample(235),(400,55,1),tracking=True)=="replace"
    assert rule("first_translation",replace(old(),translated=True),235)=="replace"
    assert handoff("first_translation",old(),sample(235),(400,55,1),tracking=True)=="first_translation"
    assert rule("first_translation",None,235)=="replace"  # exact landing
    with pytest.raises(ValueError):
        rule("combined",old(),235)


def test_never_renew_and_apply_on_first_real_motion():
    queued = replace(old(),queued=235)
    assert rule("first_translation",queued,236)=="first_translation"
    assert rule("first_translation",queued,237)=="first_translation"
    assert rule("first_translation",queued,238)=="apply_latest"
    assert rule("first_translation",replace(queued,translated=True),236)=="apply_latest"
    assert rule("first_translation",replace(queued,first_due=245),240)=="first_translation"
    assert rule("first_translation",replace(queued,first_due=245),245)=="first_translation"
    assert rule("first_translation",replace(queued,first_due=245),246)=="apply_latest"
    assert rule("first_translation",replace(old(),first_due=None),235)=="replace"
    assert rule("first_translation",replace(old(),translated=True),234)=="normal"


@pytest.mark.parametrize("mode",["refresh","same_lattice","first_translation"])
def test_withdrawal_and_expiry(mode):
    src=old()
    assert rule(mode,src,235,reset=True)=="replace"
    assert handoff(mode,src,sample(235),KEY,tracking=False)=="replace"
    assert handoff(mode,src,sample(235),KEY,tracking=True,old_blocked=True)=="withdraw"
    for state in ("finished","wait_reselection","empty_or_degenerate"):
        assert rule(mode,src,235,state=state,source_frame=None,valid_through=None,goal=None)=="no_goal"
    for bad in (dict(source_frame=230,valid_through=234,state="held"),
                dict(valid_through=240),dict(state="held"),dict(source_frame=None),dict(goal=None)):
        with pytest.raises(ValueError):
            rule(mode,src,235,**bad)


def test_turn_tails_reverse_and_small_motion():
    assert leading_ticks([(0,0,0),(0,0,.463647609),(0,0,pi/4),(.04,.04,pi/4)])==8
    assert leading_ticks([(0,0,.583647609),(0,0,.463647609),(0,0,0),(.04,0,0)])==6
    assert leading_ticks([(0,0,0),(-.005,0,0)])==1
    assert leading_ticks([(0,0,pi-.001),(0,0,-pi+.001)]) is None
    assert leading_ticks([(0,0,0),(0,0,.1)]) is None
    assert leading_ticks([(0,0,0)]) is None
