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

    def set_route(self, v, target, start=(0,0,0), rechecked=False):
        t = v * viewer.STEP
        home = [1,0,0]
        end = target or home
        m = viewer.math.dist(start[:2], end[:2])
        self.track[v-1].update(x=start[0], y=start[1], yaw=start[2])
        self.events[v-1]["result"].update(
            measured_pose=list(start), final_goal=home, intermediate=target is not None,
            intermediate_target=target, planned_end=end[:], path_m=m, revalidated=rechecked,
            status="revalidated" if rechecked else ("verified_prefix" if target else "verified"))
        path = dict(topic="path", frame="map", stamp_ns=t, poses=3, length_xy_m=m,
                    start=[*start[:2],99], start_yaw=start[2], end=[*end[:2],-42], end_yaw=end[2])
        goal = dict(topic="goal", frame="map", stamp_ns=t, xyz=[1,0,37], yaw=0)
        self.events.extend([path,goal])
        return path,goal

    def test_local_change_and_resume_are_current_not_previous_action(self):
        self.set_route(1, [0,0,1])
        self.set_route(2, [.5,0,1], (0,0,1))
        self.set_route(3, None, (.5,0,1))
        self.save()
        result = viewer.build(self.e,self.t)
        a,b,c = result["frames"]
        self.assertEqual(a["nav"]["local"],[0,0,1])
        self.assertEqual(b["nav"]["published"],[1,0,0])
        self.assertEqual([b["metStation"],b["nav"]["station"],b["source"]],[1,2,0])
        self.assertEqual(c["metStation"],2)
        self.assertNotIn("local",c["nav"])
        self.assertIn([2,"重接整路"],result["marks"])
        self.assertEqual([r["still"] for r in (a,b,c)],[0,0,0])

    def test_rotation_only_wraps_yaw_and_allows_revalidated_path(self):
        p,_ = self.set_route(1,[0,0,1],rechecked=True)
        p["end_yaw"] += viewer.math.tau
        self.save()
        n = viewer.build(self.e,self.t)["frames"][0]["nav"]
        self.assertTrue(n["localXY"])
        self.assertFalse(n["localAligned"])
        self.assertEqual(n["path_m"],0)

    def test_ambiguous_or_inconsistent_station_is_never_plotted(self):
        p,g = self.set_route(1,[0,0,1])
        n = self.events[0]["result"]
        for obj,key,bad in [(p,"stamp_ns",5),(p,"frame","odom"),(p,"poses",1),
                            (p,"end_yaw",0),(p,"end",[1,0,1]),(p,"length_xy_m",2),
                            (p,"start_yaw",1),(n,"intermediate",False),(n,"ok",False),
                            (n,"status","rejected"),(n,"map_ns",None),(n,"at_final_goal",True),
                            (n,"planned_end",[0,0,0]),(g,"yaw",.02),(g,"stamp_ns",0)]:
            with self.subTest(key=key,bad=bad):
                original = obj.copy()
                obj[key] = bad
                self.save()
                f = viewer.build(self.e,self.t)["frames"][0]
                self.assertNotIn("local",f["nav"] or {})
                self.assertTrue(f["warnings"])
                obj.clear()
                obj.update(original)
        for obj in (p,g,self.events[0]):
            self.events.append(obj)
            self.save()
            f = viewer.build(self.e,self.t)["frames"][0]
            self.assertNotIn("local",f["nav"] or {})
            self.assertTrue(f["warnings"])
            self.events.pop()

    def test_gap_and_missing_status_never_carry_an_endpoint(self):
        self.set_route(1,[0,0,1])
        self.set_route(2,[0,0,1],rechecked=True)
        self.set_route(3,None)
        self.track[2]["source_status"] = self.events.pop(1)["result"]
        self.save()
        result = viewer.build(self.e,self.t)
        a,b,c = result["frames"]
        self.assertIsNone(b["nav"])
        self.assertIn("navigation_status",b["missing"])
        self.assertIsNone(c["source"])
        self.assertNotIn([2,"重接整路"],result["marks"])
        self.track.pop(1)
        self.save()
        self.assertNotIn([1,"重接整路"],viewer.build(self.e,self.t)["marks"])


if __name__ == "__main__":
    unittest.main()
