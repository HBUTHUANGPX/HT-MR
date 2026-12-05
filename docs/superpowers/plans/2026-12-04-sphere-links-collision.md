# Sphere/links self-collision implementation plan

**Goal:** Complete normalized config → sphere geometry → collision rows for the original spheres and links branches.
**Architecture:** Add sphere_collision.hpp/cpp with explicit sphere/frame/slot and pair/tolerance/margin data. Keep dense link selection separate from recomputed pair clearance; wire resolved geometry into existing engine rows.
**Tech stack:** C++20/Eigen; external pinned Python frax/EMR oracle for fixtures only.
**Spec:** User's 2026-12-04 handoff; original EMR LinkPairSelfCollision and frax 0.2.0 SelfCollisionConstraint.

- [x] Generate and run original oracle cases before production changes: full G1 geometry order, sparse/tied blocks, all/top-k selection, multiple pairs, default margins, root restrictions.
- [x] Add failing dedicated native integration/reference tests and append CMake targets.
- [x] Implement sphere_collision.*; resolve geometry without floor replacements removing collision spheres; preserve pair expansion order and zero pose margin.
- [x] Wire configure/engine for both modes, retaining capsule-only activity smoothing and original sphere penalty behavior.
- [x] Run focused reference/config/engine checks and available full CTest; record numerical limits and blockers.

Only authorized configure/geometry_assets/engine headers and sources, new sphere_collision files, dedicated tests/fixtures, and additive CMake changes. No main QP, targets, or unrelated concurrent changes. Existing specification is approved; no further approval gate. Do not claim whole-pipeline bitwise parity from row-level tolerance checks.
