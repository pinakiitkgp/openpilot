# StarPilot Jetlink v0.11.0 patch

This handoff contains the original comma-side Jetlink update for you to integrate into Bob. The patch includes automatic model switching and fallback, USB-C recovery, and offline model selection. [Source commit](https://github.com/pinakiitkgp/openpilot/commit/1b2e6ea90c6bb3a63c8d2ec1bd6cca53de373708)

Download `0001-starpilot-jetlink-v0.11.0.patch` from this PR and run `git am /path/to/0001-starpilot-jetlink-v0.11.0.patch` on an integration branch. Expect conflicts in the gadget owner and model joining code. Review the handover policy while engaged and preserve Bob's additional USB interfaces. If you keep a prebuilt receipt, regenerate it after resolving the final tree.

The source commit passed simulation and unit tests in StarPilot. Bob integration and hardware verification are pending.
