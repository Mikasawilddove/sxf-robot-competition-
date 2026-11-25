"""Use the fitted map when considering higher empty-cargo limits."""
from pathlib import Path
import sys


def open_segments(grid, keepout, radius=.22):
    from suat_mission.navigation.field_routes import StaticPlanner

    padded = radius+.04
    checker = StaticPlanner(grid,radius=padded)
    return lambda a,b: (checker.segment_free(a,b)
                        and keepout.segment_clear(a,b,padded))


def load_open_segments(baseline):
    root = Path(baseline).resolve()
    sys.path.insert(0,str(root/"src/suat_mission/src"))
    from suat_mission.navigation.classification_contour import ClassificationContour
    from suat_mission.navigation.pickup_keepout import PickupKeepout
    from suat_mission.navigation.saved_grid import load_saved_grid

    raw = load_saved_grid(root)
    contour = ClassificationContour.load(root,raw)
    mask = PickupKeepout.load(root,raw,"data/navigation/central_pickup_keepout_fitted.json")
    return open_segments(contour.apply(raw) if contour else raw,mask)
