#!/usr/bin/env python3
"""
The two EKF views as a saved Rerun layout: Rerun's data file and its blueprint.

    pixi run -e rerun python tools/ekf_views_rerun.py /tmp/views/<drive>.npz
    pixi run -e rerun rerun /tmp/views/<drive>.rrd /tmp/views/<drive>-layout.rbl

The .npz comes from tools/ekf_views.py: every series of every view, in SI units on one time
axis, and the layout (tools/ekf_views.yaml) as JSON. This writes <npz stem>.rrd (the data,
under /<view>/<panel>/<series>) and <npz stem>-layout.rbl (the layout: a tab per view, its
panels stacked on one time axis beside its map). Rerun's own MCAP reader plots the IMU but
not nav_msgs/Odometry, hence this step. Read-only; the rerun env has no ROS and no PyYAML.
"""

import json
from pathlib import Path
import re
import sys

import numpy as np
import rerun as rr
import rerun.blueprint as rrb

APP = 'aav_ekf_views'


def slug(text):
    """Return an entity-path-safe name."""
    return re.sub(r'[^A-Za-z0-9]+', '_', text).strip('_').lower()


def main(npz_path):
    """Write <stem>.rrd and <stem>-layout.rbl beside the .npz."""
    out = str(Path(npz_path).with_suffix(''))
    d = np.load(npz_path)
    views = json.loads(str(d['__views__']))
    rr.init(APP, spawn=False)
    rr.save(f'{out}.rrd')
    tabs = []
    for vname, view in views.items():
        plots = []
        for panel in view['panels']:
            origin = f'/{vname}/{slug(panel["name"])}'
            for s in panel['series']:
                key = f'{vname}|{panel["name"]}|{s["label"]}'
                if f'{key}|t' not in d:
                    continue  # absent in this recording: ekf_views.py's printout says so
                ent = f'{origin}/{slug(s["label"])}'
                rr.log(ent, rr.SeriesLines(names=s['label'], widths=float(s.get('width', 1))),
                       static=True)
                rr.send_columns(ent, indexes=[rr.TimeColumn('time', duration=d[f'{key}|t'])],
                                columns=rr.Scalars.columns(scalars=d[f'{key}|y']))
            plots.append(rrb.TimeSeriesView(origin=origin, name=panel['name']))
        for s in view['map']['series']:
            key = f'{vname}|MAP|{s["label"]}'
            if f'{key}|t' not in d:
                continue
            xy = np.column_stack([d[f'{key}|x'], d[f'{key}|y']])
            ent = f'/{vname}/map/{slug(s["label"])}'
            if s.get('dots'):
                rr.log(ent, rr.Points2D(xy, radii=0.05), static=True)
            else:
                rr.log(ent, rr.LineStrips2D([xy]), static=True)
        tabs.append(rrb.Horizontal(
            rrb.Vertical(*plots, name='on one time axis'),
            rrb.Spatial2DView(origin=f'/{vname}/map', name=view['map']['name']),
            column_shares=[2, 1], name=view['title']))
    blueprint = rrb.Blueprint(rrb.Tabs(*tabs), collapse_panels=True)
    rr.send_blueprint(blueprint)
    blueprint.save(APP, f'{out}-layout.rbl')
    print(f'wrote {out}.rrd and {out}-layout.rbl')


if __name__ == '__main__':
    if len(sys.argv) != 2:
        sys.exit('usage: ekf_views_rerun.py <views.npz>')
    main(sys.argv[1])
