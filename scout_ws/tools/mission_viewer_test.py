"""Standard-library regression tests. Fixtures exercise parsing only, never research results."""
from contextlib import redirect_stderr, redirect_stdout
import io
import json
from pathlib import Path
import tempfile
import unittest

try:
    from . import mission_viewer as viewer
except ImportError:
    import mission_viewer as viewer


class ViewerTest(unittest.TestCase):
    def setUp(self):
        d = tempfile.TemporaryDirectory()
        self.addCleanup(d.cleanup)
        root = Path(d.name)
        self.e, self.t, self.out = root/"record", root/"feedback", root/"new.html"
        self.args = ["--events", str(self.e), "--trajectory", str(self.t), "--output", str(self.out)]
        self.events = []
        self.track = []
        for v in range(1, 4):
            time = v * viewer.STEP
            nav = dict(stamp_ns=time, plan_ns=time, map_ns=time, version=v,
                       measured_pose=[0,0,0,0], measured_m2=1.5*v, target=[1,0,0],
                       prior_cells=4, status="verified", ok=True, path_poses=3)
            self.events.append(dict(topic="navigation_status",result=nav))
            self.track.append(dict(stamp_ns=time, x=0, y=0, yaw=0, turn_rad=0, signed_m=0,
                                   source_version=v-1, source_plan_ns=time-viewer.STEP,
                                   nav_ack_ns=time-viewer.STEP))

    def save(self):
        for p, data in ((self.e,self.events),(self.t,self.track)):
            p.write_text("".join(json.dumps(r)+"\n" for r in data), encoding="utf-8")

    def invoke(self):
        with redirect_stderr(io.StringIO()), redirect_stdout(io.StringIO()):
            return viewer.main(self.args)

    def test_order_and_gap(self):
        self.events.reverse()
        del self.events[1]
        self.save()
        a,b,c = viewer.build(self.e,self.t)["frames"]
        self.assertEqual(a["nav"]["version"],1)
        self.assertIsNone(b["nav"])
        self.assertEqual(b["source"],0)
        self.assertIsNone(c["source"])
        self.assertEqual(c["nav"]["measured_m2"],4.5)
        self.track.pop(1)
        self.save()
        self.assertTrue(viewer.build(self.e,self.t)["frames"][1]["gap"])

    def test_reversed_or_duplicate_feedback(self):
        self.track.reverse()
        self.save()
        self.assertEqual(self.invoke(),2)
        self.track[1] = self.track[0]
        self.save()
        self.assertEqual(self.invoke(),2)
        self.assertFalse(self.out.exists())

    def test_conflict_and_late_summary(self):
        self.events.append(self.events[0])
        self.events[1]["result"]["plan_ns"] += viewer.STEP
        self.save()
        a,b,c = viewer.build(self.e,self.t)["frames"]
        self.assertIsNone(a["nav"])
        self.assertIsNone(b["nav"])
        self.assertIsNone(c["source"])
        self.assertTrue(a["warnings"] and b["warnings"])

    def test_reject_wrong_pose_and_malformed(self):
        self.events[1]["result"]["measured_pose"][0] = 2
        self.save()
        self.assertEqual(self.invoke(),2)
        self.e.write_text('{"broken":\n',encoding="utf-8")
        self.assertEqual(self.invoke(),2)
        self.assertFalse(self.out.exists())

    def test_safe_embedded_data_and_no_overwrite(self):
        marker = '</script><script>window.__injected=1</script><img src=x onerror=alert(2)>'
        self.events[0]["result"]["status"] = marker
        self.events.append(dict(topic="execution_status",result=dict(stamp_ns=viewer.STEP,scene=marker)))
        self.save()
        self.assertEqual(self.invoke(),0)
        body = self.out.read_text(encoding="utf-8")
        self.assertNotIn(marker,body)
        self.assertNotIn("<img src=x",body)
        self.assertEqual(body.count("</script>"),2)
        payload = body.split('type="application/json">',1)[1].split("</script>",1)[0]
        self.assertEqual(json.loads(payload)["scene"],marker)
        self.out.write_text("keep",encoding="utf-8")
        self.assertEqual(self.invoke(),2)
        self.assertEqual(self.out.read_text(),"keep")
        other=self.out.with_name("existing.html")
        other.symlink_to(self.out)
        self.args[-1]=str(other)
        self.assertEqual(self.invoke(),2)
        self.assertEqual(self.out.read_text(),"keep")

    def test_distinct_source_and_same_frame_decision(self):
        self.events[1]["result"].update(target=[2,0,0], decision_version=2, decision_id=2,
                                        decision_status="selected")
        self.track[2]["source_version"]=10
        self.save()
        data=viewer.build(self.e,self.t)
        a,b,c=data["frames"]
        self.assertEqual(b["nav"]["target"],[2,0,0])
        self.assertEqual(data["frames"][b["source"]]["nav"]["target"],[1,0,0])
        self.assertIsNone(c["source"])
        self.assertTrue(c["warnings"])


if __name__ == "__main__":
    unittest.main()
