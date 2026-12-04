# SLEEF native dependency

Upstream: https://github.com/shibatch/sleef
Commit: 5a1d179df9cf652951b59010a2d2075372d67f68 (3.8.0)
This is the SLEEF submodule pinned by the external local Torch 2.15.0 oracle,
PyTorch commit d0f2af8b66b20da4baa50644c0cd3f887a2eae2e.
License: LICENSE.txt (Boost Software License 1.0).

Native build source retained without changes. Documentation and optional
benchmark plotting scripts are omitted; tests, DFT, QUAD and benchmarks are off
in the HT-MR build. No Python or Torch runtime dependency is used.
Only Apple AArch64 vector sin/cos have local exact-reference evidence so far.
