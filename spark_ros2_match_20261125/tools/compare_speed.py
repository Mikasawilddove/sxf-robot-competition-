"""Compare the Noetic baseline and Jazzy candidate using the same recorded routes."""
import argparse
import json
from functools import partial
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parent.parent
sys.path[:0] = [str(ROOT/"replay-data"),str(ROOT/"ros2/src/spark_score_nav")]
import replay_navigation as recorded
from spark_score_nav.path_tracker import project_pose
from spark_score_nav.route_clearance import open_segments
from spark_score_nav.speed_schedule import AdaptiveTracker, TEST_CEILINGS


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--context", action="store_true")
    parser.add_argument("--report", type=Path)
    args = parser.parse_args()
    legs = recorded.recordings()
    reference = recorded.SPEED
    fit = json.loads((recorded.DATA/"navigation_comparison.json").read_text())["model"]
    keys = ("rmse","delay_s","time_constant_s","gain")
    dynamics = [[fit[axis][name] for name in keys] for axis in ("linear","angular")]
    raw = recorded.load_saved_grid(recorded.ROOT)
    contour = recorded.ClassificationContour.load(recorded.ROOT,raw)
    mask = recorded.PickupKeepout.load(
        recorded.ROOT,raw,"data/navigation/central_pickup_keepout_fitted.json")
    grid = contour.apply(raw)
    results = {}
    precision = partial(AdaptiveTracker,linear_latency_s=.26,angular_latency_s=.24)
    variants = (
            ("noetic",recorded.PathTracker,reference,20),
            ("adaptive_same_ceiling",AdaptiveTracker,reference,20),
            ("adaptive_higher_ceiling",AdaptiveTracker,TEST_CEILINGS,20),
            ("adaptive_40hz",AdaptiveTracker,TEST_CEILINGS,40),
            ("adaptive_60hz",AdaptiveTracker,TEST_CEILINGS,60),
            ("calibrated_braking_40hz",precision,TEST_CEILINGS,40),
            ("predicted_pose_40hz",AdaptiveTracker,TEST_CEILINGS,40),
            ("contextual_empty_route_40hz",AdaptiveTracker,TEST_CEILINGS,40))
    if args.context:
        variants = [item for item in variants if item[0] in
                    ("adaptive_40hz","contextual_empty_route_40hz")]
    for name, model, limits, hz in variants:
        recorded.SPEED = limits
        rows = []
        clearance = open_segments(grid,mask)
        for leg,_ in legs:
            selected = model
            if name=="contextual_empty_route_40hz" and leg["plan"].get("payload_outer_radius_mm") is None:
                selected = partial(model,open_segment=clearance)
            rows.append(dict(route=leg["name"], **recorded.replay(
                leg,selected,grid,mask,dynamics,updated=True,control_hz=hz,
                project_pose=project_pose if name=="predicted_pose_40hz" else None)))
        totals = {"seconds":round(sum(row["seconds"] for row in rows),2),
                  "reversals":sum(row["reversals"] for row in rows),
                  "turn_starts":sum(row["turn_starts"] for row in rows),
                  "max_xy_cm":max(row["position_error_cm"] for row in rows),
                  "max_yaw_deg":max(row["yaw_error_deg"] for row in rows),
                  "peak_command_mps":max(row["peak_command_mps"] for row in rows),
                  "peak_command_radps":max(row["peak_command_radps"] for row in rows),
                  "accepted_routes":sum(row["completed"]
                       and row["seconds"] <= row["deadline_s"]
                       and row["position_error_cm"] <= row["xy_tolerance_cm"]
                       and row["yaw_error_deg"] <= row["yaw_tolerance_deg"]
                       and not (row["collision_samples"] or row["center_crossing_samples"])
                       for row in rows)}
        results[name] = {"ceilings":limits,"control_hz":hz,"totals":totals,"routes":rows}
        print(name,json.dumps(totals),flush=True)
    name = "context_speed_comparison.json" if args.context else "speed_comparison.json"
    output = args.report or ROOT/name
    output.write_text(json.dumps(results,indent=2)+"\n")
    if args.context and any(r["totals"]["accepted_routes"] != len(legs) for r in results.values()):
        raise SystemExit("A route failed its original replay acceptance criteria")


if __name__ == "__main__":
    main()
