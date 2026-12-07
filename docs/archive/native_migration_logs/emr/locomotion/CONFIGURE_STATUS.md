# Config to engine bridge

configure_engine maps normalized locomotion fields into native solver settings,
checking robot joint order, applying joint limit/velocity overrides, damping
groups, gain/solver settings and root smooth weights. Velocity division remains
in engine.cpp, once per substep as in upstream. Floor flag defaults to the config.

Collision assets are intentionally a required pre-resolved input. The bridge
cannot replace source fixed-frame reduction, sphere replacement and zero-pose
margin preparation. Missing resolution throws rather than silently dropping rows.
Sphere/link self-collision branches are explicitly unimplemented in this bridge.
A resolved empty foot set suppresses no-slip as upstream does, but warning emission
is not yet reproduced. SCA activity callback still needs caller construction from
near/decay and pair-mask. Do not treat this bridge as a complete configured CLI.

Standalone test uses shipped G1 SOMA config with floor and self-collision explicitly
disabled, confirms dimensions and frame step, and verifies unresolved geometry is
rejected. No numerical full-motion acceptance is implied.
