"""Read the optional floor markers without starting the camera or arm."""

import importlib.util
from pathlib import Path


def observe_zone_markers(root, image):
    """Call the teammate's image-only decoder without launching its arm/camera CLI."""
    folder = Path(root) / 'src/suat_mission/zone'
    spec = importlib.util.spec_from_file_location('suat_field_zone_vision', folder / 'zone_vision.py')
    vision = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(vision)
    library = vision.load_marker_library(str(folder / 'zone_markers'))
    # A one- or two-template library cannot establish a unique B/C/D match.
    _, markers = vision.read_zone_markers(image, library if set(library) == {'B', 'C', 'D'} else {})
    return [dict(zone=m['zone'], source=m['source'], text=m['text'],
                 cx=float(m['cx']), quad=m['quad'].tolist())
            for m in sorted(markers, key=lambda m: m['cx'])]
