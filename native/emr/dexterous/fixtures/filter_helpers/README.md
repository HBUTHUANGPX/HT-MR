# Original Linux filter helper fixtures

Generated outside the repository by `/home/ubuntu/HPX_LOCO_2/htmr-regression/filter-helpers/freeze-follow.py`, importing the unchanged original `extreme_motion_retargeting.tasks.dexterous.filter` at commit `67ad41c3997b810b0a6b779155f7d9dd57928074` through the existing oracle environment. Expected outputs come only from that Python source, never native outputs.

90 cases / 10,557 float64 output values, including smooth_pose (reference/contact-aware and ordinary, spikes, short no-op, even and oversized windows), blend_pose (endpoint/fractional/extrapolated weights, crossing pi), contact_blend (no/all/intermittent contact; even and oversized windows; chart continuity), and follow_weight (zero/short branches, translation and rotating fractional weights; erosion 1/4/9).

Binary layout: magic HTFH0001, little-endian u32 count; each record contains u32 operation, input-array count, parameter count; float64 parameters; input arrays; u32 output count; output arrays. Each array stores u32 rank, u32 dimensions, row-major float64 payload (scalar rank zero has one value). Operation IDs: 0 blend_pose, 1 contact_blend, 2 smooth_pose, 3 follow_weight. See manifest.json for ordered case names and SHA256. Native test uses memcmp, including signed zero, and fails on any difference. Test currently targets Linux little-endian x86_64.

Python code is deliberately external. Earlier 30-case and 78-case freezes and failed native reports are preserved in the external work directory; this fixture is their 90-case superset.
