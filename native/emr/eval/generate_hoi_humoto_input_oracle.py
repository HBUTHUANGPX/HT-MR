#!/usr/bin/env python3
"""Reference oracle for converted HUMOTO NPZ; never reads/converts raw GLB.

Requires existing converted_root/name.npz and SMPL-X/MANO models. Generated
JSON contains arrays, not model assets. Test: htmr-test-emr-hoi-humoto oracle.json.
"""
import argparse
import json
import sys
from pathlib import Path


def main():
    p = argparse.ArgumentParser(__doc__)
    for key in ('reference-root', 'converted-root', 'body-models', 'mano-models', 'out'):
        p.add_argument('--' + key, type=Path, required=True)
    p.add_argument('--sequence', required=True)
    a = p.parse_args()
    sys.path.insert(0, str(a.reference_root))
    import numpy as np
    import torch
    torch.set_num_threads(1)
    from extreme_motion_retargeting.datasets.humoto_hoi import load_humoto_hoi, read_converted
    d = read_converted(a.sequence.split('/')[0], a.converted_root)
    total = len(d['poses'])
    cases = []
    # Both paths must extract anchors over the full crop before max_frames.
    for name, window, maximum in [('contact', None, None), ('limited', None, 2),
                                  ('window', (1, total), 2)]:
        if name == 'window' and total < 2:
            continue
        clip = load_humoto_hoi(a.sequence, a.converted_root, window=window,
                              max_frames=maximum, anchor_cache=False,
                              body_models=a.body_models, mano_dir=a.mano_models)
        data = dict(name=name, window=window, max_frames=maximum, fps=clip.fps,
                    source_frames=clip.meta['source_frames'], object=clip.meta['object'],
                    object_open_cavity=clip.meta['object_open_cavity'],
                    object_poses=clip.object_poses, body_positions=clip.body.positions,
                    body_rotations=clip.body.rotations, hands={})
        for side in ('right', 'left'):
            dex = clip.dexterous[side]
            data['hands'][side] = dict(vertices=clip.hands[side].vertices,
                keypoints=clip.hands[side].keypoints, c=dex.anchors.c,
                d=dex.anchors.d, F=dex.anchors.F, active=dex.anchors.active,
                anchor_extraction_frames=dex.episode.meta['anchor_extraction_frames'])
        cases.append(data)
    def encode(x):
        if isinstance(x, np.ndarray): return x.tolist()
        if isinstance(x, np.generic): return x.item()
        raise TypeError(type(x).__name__)
    a.out.parent.mkdir(parents=True, exist_ok=True)
    a.out.write_text(json.dumps(dict(schema=1, sequence=a.sequence,
        converted_root=str(a.converted_root.resolve()), body_models=str(a.body_models.resolve()),
        mano_models=str(a.mano_models.resolve()), cases=cases), default=encode) + '\n')
    print(a.out)


if __name__ == '__main__':
    main()
