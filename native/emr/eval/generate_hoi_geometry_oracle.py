#!/usr/bin/env python3
"""Original HOI geometry oracle; no native outputs are used as expectations.

python generate_hoi_geometry_oracle.py --reference-root REFERENCE --out oracle.json
Then: htmr-test-emr-hoi-geometry oracle.json
"""
import argparse
import hashlib
import json
from pathlib import Path
import sys

import numpy as np
import scipy
import trimesh


def main():
    parser = argparse.ArgumentParser(__doc__)
    parser.add_argument('--reference-root', required=True, type=Path)
    parser.add_argument('--out', required=True, type=Path)
    args = parser.parse_args()
    sys.path.insert(0, str(args.reference_root))
    from extreme_motion_retargeting.eval.hoi import ObjectSDF, hull_samples
    from extreme_motion_retargeting import prep
    # Avoid derived-table cache dependence in expected values.
    if hasattr(prep, 'fast_prep'):
        prep.fast_prep = lambda: False
    box = trimesh.creation.box(extents=[.011, .013, .017])
    p = np.asarray(box.vertices)
    hulls = []
    for name, points, radii, spacing, cap, seed in [
        ('box', p, np.zeros(len(p)), .003, 40, 7),
        ('sphere', np.array([[.001, -.002, .003]]), np.array([.009]), .0015, 40, 11),
        ('capsule', np.array([[0, 0, -.007], [0, 0, .007]]), np.array([.004, .004]), .002, 40, 3),
    ]:
        samples = hull_samples(points, radii, spacing, cap, seed)
        hulls.append(dict(name=name, points=points.tolist(), radii=radii.tolist(),
                          spacing=spacing, cap=cap, seed=seed, expected=samples.tolist()))
    cup = trimesh.Trimesh(box.vertices, box.faces[box.face_normals[:, 2] < .9], process=False)
    queries = np.array([[0, 0, 0], [.001, .002, .003], [.0055, 0, 0], [.02, -.01, 0],
                        [.1, -.1, .1], [0, 0, .006], [0, 0, -.007]])
    sdfs = []
    for name, mesh, cavity, pocket in [
        ('closed-shell', box, False, None),
        ('open-cavity', cup, True, None),
        ('open-handfree', cup, True, np.array([[0., 0., .002], [.001, 0, .003]])),
    ]:
        grid = ObjectSDF.build(np.asarray(mesh.vertices), np.asarray(mesh.faces), cavity,
                               cache=False, pocket_points=pocket,
                               pocket_seed_m=.002, pocket_radius_m=.004)
        sdfs.append(dict(name=name, vertices=mesh.vertices.tolist(), faces=mesh.faces.tolist(),
                         cavity=cavity, pocket=None if pocket is None else pocket.tolist(),
                         seed=.002, radius=.004, origin=grid.origin.tolist(), pitch=grid.pitch,
                         shape=list(grid.grid.shape), grid=grid.grid.ravel().tolist(), info=grid.info,
                         queries=queries.tolist(), expected=grid(queries).tolist()))
    source = args.reference_root / 'extreme_motion_retargeting/eval/hoi.py'
    output = dict(schema=1, reference_sha256=hashlib.sha256(source.read_bytes()).hexdigest(),
                  numpy=np.__version__, scipy=scipy.__version__, trimesh=trimesh.__version__,
                  hulls=hulls, sdfs=sdfs)
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(output, separators=(',', ':')) + '\n')
    print(f'{args.out}: {len(hulls)} hulls, {len(sdfs)} full grids')


if __name__ == '__main__':
    main()
