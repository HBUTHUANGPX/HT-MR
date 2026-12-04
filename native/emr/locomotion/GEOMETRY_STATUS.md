# Native G1 geometry integration

The config-based resolver now loads original collision YAML, floor points,
body points, foot farthest samples, capsule ordering and sorted pair/exclusion
sets. G1 resolves to 36 capsules, 545 pairs, two foot-point groups, 28 body-point
groups and 64 no-slip points. All links have point replacements, hence no floor
spheres remain. Pair identities match original EMR; zero-pose margins retain
max 1.56e-17 arithmetic differences. See geometry-assets-parity.json.

Only config: sources are implemented. Alternate sphere/link collision solvers,
general source registry, exact warnings and broader robot validation remain.
