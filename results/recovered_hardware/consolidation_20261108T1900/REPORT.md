# Canonical stationary integration

Final main commit: 9f6d201eb4d30bc2d355c2c27d4f43cf57c59ab1
Implementation commit: a952910cf5ff1a4759fbcf9cd6bc832963e54e08 on jelsayyid/radar-navigation main.
Primary checkout: ~/radar_integration_ws/src/radar_navigation; one radar_navigation ROS package.
Wenqian's workspace stays at 9bee692 as an archival checkout; exact original
history is also in canonical docs/provenance/wenqian_9bee692.bundle.

Start from a fresh terminal:
`~/radar_integration_ws/src/radar_navigation/scripts/start_stationary.sh viewer:=true`
Stop: Ctrl+C in that terminal. All test processes were stopped.
Default mount: (0.150,0.060,0.190) m, identity rotation, exactly one TF publisher.
No old overlay required; one live serial driver -> cloud-input perception.

Build: clean /opt-only success. Offline: 29 pass. Middleware: 5 pass and one
real optional Nav2 native teardown failure; no cascading errors and no hidden
skip. Required stationary tests pass. Normal non-symlink install and both
complete-system tests pass outside source; independent prefix-only imports pass.
See native diagnostic logs and docs/NAV2_NATIVE_TEARDOWN.md for the unresolved
ROS CallbackGroup destructor issue outside the stationary runtime.

Real 15.016 s smoke: source/raw/processed 150 each, maps 75; ~10 Hz / 5 Hz;
healthy status, viewer HTTP 200, one default TF, no command publisher, clean
system/recorder exits 0 and sensorStop. Raw smoke bag: physical_smoke/bag/.
The raw bag is not a new surveyed spatial experiment. No movement commanded.

Full runtime file hashes and compact results are committed under
results/consolidation_20261108. Source files in the published tree match the
physically tested runtime hashes. PROGRESS.md has the chronological decisions,
failed approaches, corrections, quantitative physical evidence and open limits.
Raw recordings/logs/build backups/GDB diagnostic remain on Jetson outside Git.
