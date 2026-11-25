"""An operator-confirmed table outline in a derived planning grid; never edit /map."""
import json
import math
from pathlib import Path

import numpy as np

from suat_mission.navigation.map_identity import validate_map_identity


CONTOUR_FILE = 'data/navigation/classification_table_contour.json'


class ClassificationContour:
    def __init__(self, record, alignment, binding):
        validate_map_identity(alignment, binding)
        if (record.get('schema') != 1 or record.get('source') != 'operator_confirmed_footprint'
                or record.get('alignment_version') != alignment.get('alignment_version')):
            raise ValueError('classification contour requires the confirmed footprint and matching alignment')
        self.record = record
        self.bounds = tuple(record['field_bounds_m'])
        self.margin = float(record['replacement_margin_m'])
        self.wall_strip = float(record['preserve_wall_strip_m'])
        if (len(self.bounds) != 4 or not all(math.isfinite(v) for v in self.bounds)
                or not 0 <= self.bounds[0] < self.bounds[1] <= 3.1
                or not 0 <= self.bounds[2] < self.bounds[3] <= .6
                or not 0 < self.margin <= .15 or not .05 <= self.wall_strip < self.bounds[3]):
            raise ValueError('invalid local classification footprint')
        self.c, self.s = math.cos(alignment['theta_rad']), math.sin(alignment['theta_rad'])
        self.tx, self.ty = alignment['translation_m']
        self.binding = dict(binding, resolution=binding['resolution']/2,
                            width=binding['width']*2, height=binding['height']*2)

    @classmethod
    def load(cls, root, binding):
        path = Path(root)/CONTOUR_FILE
        if not path.is_file():
            return None
        record = json.loads(path.read_text(encoding='utf-8'))
        alignment = json.loads((Path(root)/record['alignment_file']).read_text(encoding='utf-8'))
        return cls(record, alignment, binding)

    def apply(self, grid):
        """Subdivide unchanged cells; replace only the confirmed table neighbourhood.

        The raster covers every cell intersecting the real rectangle (SAT),
        including its edge. Wall cells and all other regions retain their data.
        """
        r = grid['resolution']/2
        values = np.repeat(np.repeat(np.asarray(grid['data'], dtype=np.int8).reshape(
            grid['height'], grid['width']), 2, axis=0), 2, axis=1)
        x0, x1, y0, y1 = self.bounds
        mx0, mx1 = x0-self.margin, x1+self.margin
        my0, my1 = max(self.wall_strip, y0-self.margin), y1+self.margin
        corners = [(self.tx+self.c*x-self.s*y, self.ty+self.s*x+self.c*y)
                   for x in (mx0, mx1) for y in (my0, my1)]
        ox, oy = grid['origin']
        i0 = max(0, math.floor((min(x for x,y in corners)-ox)/r))
        i1 = min(values.shape[1], math.ceil((max(x for x,y in corners)-ox)/r))
        j0 = max(0, math.floor((min(y for x,y in corners)-oy)/r))
        j1 = min(values.shape[0], math.ceil((max(y for x,y in corners)-oy)/r))
        if i0 >= i1 or j0 >= j1:
            raise ValueError('classification footprint lies outside the selected map')
        xx, yy = np.meshgrid(ox+(np.arange(i0,i1)+.5)*r, oy+(np.arange(j0,j1)+.5)*r)
        fx = self.c*(xx-self.tx)+self.s*(yy-self.ty)
        fy = -self.s*(xx-self.tx)+self.c*(yy-self.ty)
        # Require the entire replacement cell to be inside the authorised ROI.
        projected_half = r/2*(abs(self.c)+abs(self.s))
        roi = ((fx-projected_half >= mx0) & (fx+projected_half <= mx1)
               & (fy-projected_half >= my0) & (fy+projected_half <= my1))
        u, v = fx-(x0+x1)/2, fy-(y0+y1)/2
        hx, hy = (x1-x0)/2, (y1-y0)/2
        intersects = ((abs(u) <= hx+projected_half) & (abs(v) <= hy+projected_half)
                      & (abs(self.c*u-self.s*v) <= abs(self.c)*hx+abs(self.s)*hy+r/2)
                      & (abs(self.s*u+self.c*v) <= abs(self.s)*hx+abs(self.c)*hy+r/2))
        patch = values[j0:j1,i0:i1]
        patch[roi] = np.where(intersects[roi], 100, 0)
        return dict(grid, resolution=r, width=values.shape[1], height=values.shape[0],
                    data=values.ravel().tolist())
