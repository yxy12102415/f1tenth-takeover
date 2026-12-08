import json
import math
from pathlib import Path
import subprocess
import unittest


ROOT = Path(__file__).resolve().parent
ASSETS = ROOT / "profile/assets.json"
ROUTE_START = json.loads(ASSETS.read_text())["route"][0]
CONFIG = json.loads((ROOT / "profile/compact_config.json").read_text())
LEAD_SPEED = CONFIG["straight_lead_cruise_mps"]


def point(station, offset):
    x, y, yaw = ROUTE_START
    return [x + station * math.cos(yaw) - offset * math.sin(yaw),
            y + station * math.sin(yaw) + offset * math.cos(yaw), yaw]


def run_probe(cases):
    proc = subprocess.run([str(ROOT / "bin/generic_probe"), str(ASSETS)],
                          input="".join(json.dumps(case) + "\n" for case in cases),
                          text=True, capture_output=True, check=True)
    return [json.loads(line) for line in proc.stdout.splitlines()]


class StraightLeadFootprintTest(unittest.TestCase):
    def test_new_track_needs_two_distinct_scans(self):
        cfg = CONFIG["lead_identity_v1"]
        model = next(t for t in cfg["templates"] if t["name"]=="rear_visible_template")
        sx, sy, _ = point(1.65,.16)
        points = [[sx+x,sy+y] for x,y in model["centered_xy_m"]]
        xs, ys = zip(*points)
        lead = dict(id=5,hits=6,xmin=min(xs),xmax=max(xs),ymin=min(ys),ymax=max(ys),
                    vx=0.,vy=0.,sensor_x=ROUTE_START[0],sensor_y=ROUTE_START[1])
        frames = [dict(stamp=t,points=points,occupancies=[dict(lead,stamp=t)]) for t in (100.,100.06)]
        frames.append(dict(stamp=100.51,points=[],occupancies=[]))
        frames.extend(dict(stamp=t,points=points,occupancies=[dict(lead,id=6,stamp=t)])
                      for t in (100.57,100.63))
        result, = run_probe([dict(poses=[ROUTE_START],stamp=100.,lead_identity_steps=frames)])
        self.assertTrue(result["valid"],result.get("reason"))
        self.assertEqual([s["reason"] for s in result["lead_identity"]],
                         ["confirming_candidate","associated","temporarily_unobserved",
                          "confirming_reacquisition","associated"])
        self.assertEqual(result["lead_identity"][-1]["component_ids"],[6])

    def test_lost_lead_advances_on_lane_until_original_anchor_expires(self):
        flags = dict(locked=True,route_aligned=True,s_m=1.7,d_m=.15,age_s=.67,
                     lead_length_m=.33,lead_width_m=.27,straight_motion_gate={"allowed":True})
        advanced = point(1.7+LEAD_SPEED*.70,.15)
        query = dict(poses=[advanced],stamp=100.70,occupancies=[],route_prior=True,
                     hold_terminal_passing_clearance=True,lead_only_motion_prediction=True,
                     lead_running=True,lead_has_run=True,check_prediction=[advanced],
                     lead_assumption=dict(source_scan_stamp=100.67,lead_identity=flags))
        rotated_away = dict(query,lead_assumption=dict(query["lead_assumption"],
                            lead_identity=dict(flags,straight_motion_gate={"allowed":False})))
        cases = [query,dict(query,stamp=100.81),dict(query,lead_running=False),rotated_away,
                 dict(query,check_prediction=[point(1.47,.15)])]
        results = run_probe(cases)
        self.assertEqual([q["valid"] for q in results],[False,True,True,True,True])
        self.assertEqual(results[0]["collision"]["shape_model"],"straight_lead_body_footprint")
        self.assertEqual(results[0]["collision"]["occupancy"]["stamp"],100.)

    def test_associated_lead_exception_keeps_map_and_unknown_obstacles(self):
        lead = dict(locked=True, route_aligned=True, s_m=1.7, d_m=.15, age_s=.67,
                    lead_length_m=.33, lead_width_m=.27, straight_motion_gate={"allowed":True})
        q=point(1.7+LEAD_SPEED*.70,.15)
        query=dict(poses=[q], stamp=100.70, occupancies=[], route_prior=True,
                   hold_terminal_passing_clearance=True, lead_only_motion_prediction=True,
                   lead_running=True, lead_has_run=True, check_prediction=[q],
                   lead_assumption=dict(source_scan_stamp=100.67, lead_identity=lead),
                   skip_observed_lead_prediction_guard=True)
        x,y,_=q
        unknown=dict(id=90,hits=8,stamp=100.70,xmin=x-.05,xmax=x+.05,ymin=y-.05,
                     ymax=y+.05,vx=0.,vy=0.,sensor_x=ROUTE_START[0],sensor_y=ROUTE_START[1])
        lead_case, unknown_case, map_case = run_probe([
            query, dict(query, occupancies=[unknown]),
            dict(query, check_prediction=[[-100.,-100.,0.]])])
        self.assertTrue(lead_case["valid"], lead_case.get("reason"))
        self.assertFalse(unknown_case["valid"])
        self.assertEqual(map_case["reason"], "generic_full_body_map")

    def test_static_clearance_is_euclidean_for_diagonal_echoes(self):
        pose = point(3., 0.)
        diagonal = math.sqrt(.5)

        def diagonal_line(gap):
            return [point(3.+.29+(gap-t)*diagonal, .155+(gap+t)*diagonal)[:2]
                    for t in (-.5, .5)]

        def request(hull):
            x, y = zip(*hull)
            obstacle = dict(id=90, hits=2, stamp=100., xmin=min(x), xmax=max(x),
                            ymin=min(y), ymax=max(y), vx=0., vy=0.,
                            sensor_x=pose[0], sensor_y=pose[1], latest_measured_hull=hull)
            return dict(poses=[pose], stamp=100., check_prediction=[pose],
                        hold_terminal_passing_clearance=True, lead_only_motion_prediction=True,
                        occupancies=[obstacle])

        cases = [diagonal_line(.11), diagonal_line(.06), diagonal_line(-.02),
                 [point(3.+.29+.06, .155+.06)[:2]], [point(3.+.29+.05, .155+.05)[:2]]]
        results = run_probe([request(hull) for hull in cases])
        self.assertEqual([row["valid"] for row in results], [True, False, False, True, False])
        for row in (results[1], results[2], results[4]):
            self.assertEqual(row["reason"], "generic_predicted_occupancy_conflict")

    def test_lane_pose_replaces_speed_interval_and_preserves_body_check(self):
        lead_x, lead_y, _ = point(1.7, .15)
        sensor_x, sensor_y, _ = point(1.2, -.35)
        lead = dict(id=3, hits=12, stamp=100., xmin=lead_x-.19, xmax=lead_x+.19,
                    ymin=lead_y-.31, ymax=lead_y+.16, vx=0., vy=0., fixed_world=True,
                    sensor_x=sensor_x, sensor_y=sensor_y, semantic_role="lead_vehicle",
                    lead_route_aligned=True, lead_motion_prior="constant_heading_straight",
                    lead_speed_interval_required=True, memory_state="observed")
        assumption = dict(source_scan_stamp=100.,
                          lead_identity=dict(locked=True, route_aligned=True, age_s=0., s_m=1.7,
                                             d_m=.15, lead_length_m=.33, lead_width_m=.27))
        at_side = [point(1.7+LEAD_SPEED*.05*i, -.30) for i in range(21)]
        converging = [point(1.7+LEAD_SPEED*.05*i, -.30+.022*i) for i in range(21)]
        query = dict(poses=at_side[:1], stamp=100., occupancies=[lead], route_prior=True,
                     hold_terminal_passing_clearance=True, lead_only_motion_prediction=True,
                     check_prediction=at_side)
        unknown = dict(lead, semantic_role="unclassified_obstacle")
        modeled = dict(query, lead_assumption=assumption, lead_running=True)
        cases = [
            query,
            modeled,
            dict(modeled, check_prediction=converging),
            dict(modeled, occupancies=[unknown]),
            dict(modeled, check_prediction=[[-100., -100., 0.]]),
            dict(modeled, stamp=100.51),
        ]
        results = run_probe(cases)
        self.assertEqual([row["valid"] for row in results], [False, True, False, False, False, False])
        self.assertEqual(results[2]["collision"]["shape_model"], "straight_lead_body_footprint")
        self.assertEqual(results[4]["reason"], "generic_full_body_map")
        self.assertNotEqual(results[5]["collision"]["shape_model"], "straight_lead_body_footprint")
        polygon = results[2]["collision"]["predicted_polygon_xy"]
        self.assertAlmostEqual(math.dist(polygon[0], polygon[1]), .33)
        self.assertAlmostEqual(math.dist(polygon[1], polygon[2]), .27)

    def test_coasting_lead_without_speed_fit_uses_the_latest_hull(self):
        pose = point(3., 0.)

        def request(gap):
            diagonal = math.sqrt(.5)
            hull = [point(3.+.29+(gap-t)*diagonal, .155+(gap+t)*diagonal)[:2]
                    for t in (-.27, .27)]
            xs, ys = zip(*hull)
            track = dict(id=4, hits=12, stamp=100., xmin=min(xs), xmax=max(xs),
                         ymin=min(ys), ymax=max(ys), vx=0., vy=0., has_moved=True,
                         sensor_x=pose[0], sensor_y=pose[1], memory_state="observed",
                         latest_measured_hull=hull, semantic_role="lead_vehicle",
                         lead_route_aligned=True, lead_motion_prior="constant_heading_straight",
                         lead_speed_interval_required=True)
            return dict(poses=[pose], stamp=100.33, route_prior=True, occupancies=[track],
                        hold_terminal_passing_clearance=True, lead_only_motion_prediction=True,
                        skip_observed_lead_prediction_guard=True, check_prediction=[pose])

        clear, close = run_probe([request(.12), request(.04)])
        self.assertTrue(clear["valid"], clear)
        self.assertFalse(close["valid"])
        self.assertEqual(close["collision"]["shape_model"], "straight_lead_measured_hull")
        self.assertEqual(len(close["collision"]["predicted_polygon_xy"]), 2)

    def test_return_clearance_uses_scan_pose_and_latest_lead_hull(self):
        hull = [point(s, d)[:2] for s in (3.31, 3.5) for d in (.015, .285)]
        history = hull + [point(3.9, .285)[:2]]
        xs, ys = zip(*history)
        pose = point(4., -.43)
        sensor_x, sensor_y, _ = point(3.35, -.43)
        lead = dict(id=5, hits=12, stamp=100., xmin=min(xs), xmax=max(xs),
                    ymin=min(ys), ymax=max(ys), vx=0., vy=0.,
                    sensor_x=sensor_x, sensor_y=sensor_y, semantic_role="lead_vehicle",
                    lead_route_aligned=True, lead_motion_prior="constant_heading_straight",
                    memory_state="observed", latest_measured_hull=hull)
        query = dict(poses=[pose], stamp=100., speed=1., route_prior=True,
                     plan_occupancies=[lead], initial_offset=-.43,
                     initial_incumbent=[point(4.+.05*i, -.43) for i in range(61)])
        row, = run_probe([dict(query, scan_poses=[point(4.2, -.43)])])
        terms = row["score_terms"]
        self.assertTrue(terms["pass_return_pose_at_scan"])
        self.assertAlmostEqual(terms["pass_return_ego_rear_s_m"], 3.91, places=5)
        self.assertAlmostEqual(terms["pass_return_lead_front_s_m"], 3.50, places=5)
        self.assertTrue(terms["pass_rear_clearance_confirmed"])

    def test_recent_measured_speed_takes_precedence_over_running_prior(self):
        hull = [point(s, d)[:2] for s in (1.535, 1.865) for d in (.015, .285)]
        xs, ys = zip(*hull)
        x, y, yaw = point(1.7, .15)
        track = dict(id=5, hits=12, stamp=100., xmin=min(xs), xmax=max(xs),
                     ymin=min(ys), ymax=max(ys), has_moved=True,
                     vx=.20*math.cos(yaw), vy=.20*math.sin(yaw), memory_state="observed",
                     sensor_x=x-.4, sensor_y=y-.45, latest_measured_hull=hull,
                     semantic_role="lead_vehicle", lead_route_aligned=True,
                     lead_motion_prior="constant_heading_straight")
        pose_series = [point(1.4+.0625*i, -.38) for i in range(20)] + [point(2.7, .15)]
        query = dict(poses=pose_series[:1], stamp=100., occupancies=[track], route_prior=True,
                     hold_terminal_passing_clearance=True, lead_only_motion_prediction=True,
                     lead_running=True, lead_has_run=True, check_prediction=pose_series)
        lead = dict(locked=True, route_aligned=True, s_m=1.7, d_m=.15, age_s=0.,
                    lead_length_m=.33, lead_width_m=.27)
        recent, expired = run_probe([
            dict(query, lead_assumption=dict(source_scan_stamp=100.,
                 lead_identity=dict(lead, motion_fit_age_s=age))) for age in (.05, .45)])
        self.assertTrue(recent["valid"])
        self.assertFalse(expired["valid"])
        self.assertEqual(expired["collision"]["shape_model"], "straight_lead_body_footprint")


if __name__ == "__main__":
    unittest.main()
