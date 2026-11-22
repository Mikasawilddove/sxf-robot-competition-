"""One resource selection for diagnostics, construction and execution."""
from dataclasses import dataclass

from suat_mission.vision.perception import OBJECTS


@dataclass(frozen=True)
class MissionScope:
    name: str
    sorting_points: tuple
    labels: tuple
    delivery_zones: tuple

    @property
    def required_points(self):
        return ('Classification_area',) + self.sorting_points + tuple(
            'Collection_' + zone for zone in self.delivery_zones)

    @property
    def regular_labels(self):
        return tuple(label for label in self.labels if label != 'cake')


def select_scope(name='full', sorting_points=('Sorting_W', 'Sorting_S', 'Sorting_E', 'Sorting_N')):
    if name != 'full':
        raise ValueError('the production entry supports only the full mission')
    if (not isinstance(sorting_points, (list, tuple)) or not sorting_points
            or any(not isinstance(point, str) or not point.strip() for point in sorting_points)
            or len(set(sorting_points)) != len(sorting_points)):
        raise ValueError('sorting_points must contain unique nonempty waypoint names')
    return MissionScope('full', tuple(sorting_points), ('cake',) + OBJECTS, tuple('ABCD'))


def scope_from_config(config):
    return select_scope(config.get('mission_scope', 'full'),
                        config.get('sorting_points', ('Sorting_W', 'Sorting_S', 'Sorting_E', 'Sorting_N')))
