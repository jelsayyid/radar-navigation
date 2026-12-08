import datetime
import hashlib
import json
import math
import pathlib
import shutil

out=pathlib.Path('~/radar_integration_artifacts/top_plate_20261108T1715')
repo=pathlib.Path('~/radar_integration_ws/src/radar_navigation')
stage=out/'publication'
stage.mkdir(exist_ok=True)
m=json.loads((out/'spatial_metrics.json').read_text());e=json.loads((out/'expiry_metrics.json').read_text())
experiment=json.loads((out/'experiment.json').read_text())
phases=m['phase_metrics']
clusters=m['baseline_contrast_association']['clusters']
center=experiment['reflector']['center_m']
def utc(t):return datetime.datetime.fromtimestamp(t,datetime.timezone.utc).isoformat(timespec='milliseconds')
table='| Condition | Source / processed frames | Source / processed Hz | Target ROI returns | Median occupied cells (whole map) |\n| --- | ---: | ---: | ---: | ---: |\n'
names={'baseline':'Fresh empty scene','reflector':'Foil + marker/cardboard + boxes','post_removal':'Boxes only','cleared':'All added objects removed'}
for name,p in phases.items():
    table+=f"| {names[name]} | {p['source_frames']} / {p['processed_frames']} | {p['source_hz']:.4f} / {p['processed_hz']:.4f} | {p['target_roi']['points']} | {p['occupied_cells_median']} |\n"
cluster_table='| Return group | Median x/y/z (m) | Residual to recessed center dx/dy/dz (cm) | 3D center residual |\n| --- | --- | --- | ---: |\n'
for idx,c in enumerate(clusters):
    v=c['phase']['reflector']['median_xyz_m'];d=[v[i]-center[i] for i in range(3)]
    cluster_table+=f"| {idx+1} | ({v[0]:.3f}, {v[1]:.3f}, {v[2]:.3f}) | ({d[0]*100:+.1f}, {d[1]*100:+.1f}, {d[2]*100:+.1f}) | {math.sqrt(sum(a*a for a in d))*100:.1f} cm |\n"
report=f'''# Stationary top-plate experiment — 2026-11-08

The added target assembly was detected in every surveyed target-present frame.
The two target-area occupancy cells remained occupied after removing foil and
its attached marker while retaining the boxes. After the boxes were also removed,
both cells became unknown with acquisition still running: 1.529 s and 1.639 s
after their last fresh evidence. This validates observed marking and TTL expiry,
not isolated foil accuracy or safe robot movement.

## Revisions, deployment and preservation

- Jetson: ubuntu, aarch64, Ubuntu 22.04.5, ROS 2 Humble; physical domain 30.
- Perception runtime: `8077be6a5c1cbf996d914daf03203b3f5c6771ed`.
- Preserved driver: `9bee6926c19a846af50e3197726adbf625b8291b` in
  `~/radar-bot-navigation`; no source/config/build changes there.
- Separate overlay: `~/radar_integration_ws`.
- Old calibration `(0.036,-0.065,0.185)` remains in Wenqian's checkout; a copy
  is saved as `radar_mount_previous.yaml` in this experiment.
- New operator-measured translation `(0.150,0.060,0.190)` m relative to
  `base_footprint`, nominal zero roll/pitch/yaw. Ruler uncertainty +/- 1-2 cm;
  angles visually estimated with unquantified uncertainty.
- New mount was passed through the existing driver's `mount_file` argument.
  Live graph and bag showed one `radar_tf` mount publisher and one static
  transform with the new translation and identity rotation. No duplicate TF,
  invented odometry, motor/control launch, or movement command was used.
- Plate security for movement is explicitly unverified. Operator confirmed
  the robot/radar/original scene stayed stationary throughout.

## Conditions and timing

The operator corrected the scene history before baseline collection: earlier
data may contain the reflector. No earlier recording is treated as clean absent
ground truth. This fresh baseline began only after the correction and a logged
5.007 s absent-scene settling interval; no earlier data was deleted or relabeled.

{table}

Acquisition and processed clouds stayed near 10 Hz, occupancy near 5 Hz. Every
phase had equal observed source/processed frame counts and no stale health
messages. Stage durations were approximately 30.15, 30.14, 36.97 and 39.38 s.
Transitions and operator delays are retained in the continuous recording but
excluded from stable phase comparisons. Phase timestamps are in `events.jsonl`.

The 30 x 21 cm foil opening had 16 cm cavity depth, faced the radar, and was
approximately upright. Operator confirmed that 1.00 m was measured from antenna
center to the **deepest recessed foil center**, not the front rim. Recessed
center: `(1.15,0.06,~0.19)` m; front rim approximately x=0.99 m. The conservative
physical foil box is x=[0.99,1.15], y=[-0.09,0.21], z=[0.085,0.295] m.
Target survey uncertainty is also +/- 1-2 cm; height is approximate.

The boxes were added after the empty baseline. The unsurveyed printed marker
on cardboard was behind/above and physically attached to the foil. The first
removal took **foil plus attached marker/cardboard**, retaining boxes. The second
removal took the boxes, restoring the operator-reported original room scene.
New returns therefore belong to the assembly comparison; they cannot all be
attributed to foil, marker, or support separately.

## Spatial observations and limits

The predefined analysis ROI pads the physical foil box by 0.12 m in x and 0.20 m
in y/z. Padding is an association window, not an accuracy acceptance tolerance.
There were zero source returns in this ROI in 301 baseline frames, two returns
per frame in all 301 target-present frames, two per frame in all 370 boxes-only
frames, and zero in 394 final cleared frames.

Baseline-contrast voxel association (0.1 m voxels; present-frame fraction >=20%,
increase over baseline >=20%) identified two stable modes:

{cluster_table}

These are residuals to the surveyed recessed center, **not point-target sensor
error**. The nearer mode is inside the foil's conservative physical envelope;
the farther mode lies about 8.6 cm outside that box, mostly behind it and somewhat
below it. The unsurveyed marker/supports, multipath and angular/elevation error
remain possible contributors, without a source-specific attribution claim.

In the boxes-only stage the two forward groups remained near x=1.053 and 1.222 m,
with median heights approximately 0.036 and -0.010 m. Target-present heights were
approximately 0.092 and 0.061 m, below the recessed-center height of 0.19 m.
Thus the removed assembly affected the measured elevations, but the remaining
supports continued to produce nearby planar obstacle evidence. Do not tune the
mount translation to make these mixed scatterers fit the recessed center.

The pooled median x=1.147 m falls between the two modes; its apparent 3 mm
agreement with x=1.150 m is misleading and is **not** a 3 mm accuracy result.
The centered target also does not establish left/right sign correctness or
general elevation accuracy. Nominal zero tilt and survey uncertainty limit
what this one-position extended-target experiment can establish.

## Occupancy and physical removal

Map: 200 x 200, 0.1 m cells, origin (-10,-10), fixed frame `base_footprint`.
Target-area cells 20110 and 20112 have centers (1.05,0.05) and (1.25,0.05) m.
They were occupied in >=50% target-present maps, <=5% baseline maps, and in
**100% of boxes-only maps**. Foil/marker removal alone therefore did not clear
these two obstacles; continuing box evidence refreshed them.

After all added objects were removed, actual bag values changed to -1 (unknown):

| Cell | Last fresh evidence, UTC | First unknown minus last fresh evidence | Occupied recurrence |
| --- | --- | ---: | ---: |
'''
for cell in e['cells']:
    report+=f"| {cell['index']} | {utc(cell['last_fresh_evidence']['stamp_ns']/1e9)} | {cell['expiry_after_last_fresh_evidence_s']:.6f} s | {cell['occupied_recurrences_after_expiry']} |\n"
report+=f'''
Both were unknown by {e['first_all_unknown_utc']}, matching a 1.5 s evidence TTL
plus the 0.2 s map timer. Last fresh evidence was reconstructed from accepted
metadata through the unchanged filter, distinguishing fresh measurements from
its 0.5 s point-cloud history. Actual unknown values and header timestamps came
from the recorded OccupancyGrid, not a simulated map. Other room obstacles
continued to be reported and health stayed fresh during physical removal.

Exact hand-removal times were not supplied. Foil/marker action is bounded by a
130.51 s request-to-acknowledgement interval; box action by 58.57 s. The two cells
were already unknown about 26 s before the box-removal acknowledgement. The
acknowledgement is approximate and must not be used to claim 0.1 s clearing.
The 1.529/1.639 s values are **evidence-to-map-expiry**, not exact physical
removal latency. Unknown is not demonstrated free space.

## Plots

![Source detections and physical foil envelope](../results/top_plate_20261108/spatial_returns.png)

![Return range and height distributions](../results/top_plate_20261108/range_height_distributions.png)

![Occupancy frequency by actual scene condition](../results/top_plate_20261108/occupancy_frequency.png)

![Actual cell expiry with acquisition continuing](../results/top_plate_20261108/expiry_detail.png)

## Artifacts and reproduction

Jetson artifact root: `{out}`.
Continuous SQLite3 bag: `experiment_bag/`, 1,236.054 s, 285.9 MiB, 67,780 messages.
Source 12,324; raw/processed/metadata 12,313 each; status 12,343; occupancy 6,173;
static TF 1. Requested `/tf` had no publisher/messages. Different full-bag topic
counts include recorder discovery/transition effects; hardware frame counters
remain unavailable and no hardware gap count is inferred.

The raw bag, observations JSONL, complete logs, graph snapshot, event markers,
mount files, full analysis outputs and checksums remain outside Git. Compact
metrics, metadata and plots are in `results/top_plate_20261108/`. Earlier artifact
directory `8077be6_20261108T1622` is preserved unchanged.

Use the new calibration explicitly on future stationary launches:

```bash
source /opt/ros/humble/setup.bash
source ~/radar-bot-navigation/ros2_ws/install/setup.bash
source ~/radar_integration_ws/install/setup.bash
export ROS_DOMAIN_ID=30
ros2 launch awr1843_radar radar.launch.py mount_file:=~/radar_integration_ws/src/radar_navigation/config/radar_mount_top_plate_20261108.yaml
# In a second sourced terminal:
ros2 launch radar_navigation cloud.launch.py
```

The driver's existing launch supplies the sole radar mount publisher. Do not add
a second static publisher. Wenqian's default mount file still records the old
mount, so omitting the explicit override would use the old calibration.

Reproduce analysis after sourcing the overlay (matplotlib and NumPy required):

```bash
python3 scripts/analyze_spatial_experiment.py {out}
python3 scripts/analyze_spatial_expiry.py {out}
```

Analysis invariants checked: unique mount publisher, absent command endpoints,
matched source/processed counts and ~10 Hz per phase, no stale status during
physical phases, no target-ROI returns in either clean absent phase, occupied
support-retained cells, actual -1 cell expiry in the configured TTL interval,
and no occupied recurrence in the analyzed final window. The physical collection
used unchanged runtime 8077be6; reporting/calibration/scripts do not alter its
perception algorithm. A NumPy scalar serialization error in report generation
was fixed and the complete analysis rerun; acquisition was unaffected.

All experiment processes were stopped cleanly and the radar ports released.
The driver emitted its existing rosout-context warning during shutdown after
logging `radar stopped`; this did not affect recording or physical phases.

## Next validation

Secure and remeasure the mount before movement. For spatial accuracy, use a
small surveyed reflector with an unchanged nonreflective support baseline, at
several forward/lateral/height positions; quantify angle alignment and repeatability.
This experiment demonstrates real assembly detection and evidence expiry while
also exposing extended-target/support ambiguity and elevation uncertainty.
No motion, stopping-distance, odometry or autonomous-navigation validation is
claimed. Use measurement-time odometry and `fixed_frame:=odom` for any future
authorized moving-robot experiment; never invent static odometry.
'''
(out/'REPORT.md').write_text(report)
def put(path,content=None,source=None):
    dest=stage/path;dest.parent.mkdir(parents=True,exist_ok=True)
    if source:shutil.copy2(source,dest)
    else:dest.write_text(content)
put('docs/TOP_PLATE_EXPERIMENT_2026-11-08.md',report)
put('config/radar_mount_top_plate_20261108.yaml',source=out/'radar_mount_top_plate.yaml')
for file in ['spatial_metrics.json','expiry_metrics.json','experiment.json','events.jsonl','analysis_plan.json','spatial_returns.png','range_height_distributions.png','occupancy_frequency.png','expiry_detail.png','removal_timeline.png']:
    put('results/top_plate_20261108/'+file,source=out/file)
for file in ['analyze_spatial_experiment.py','analyze_spatial_expiry.py']:
    put('scripts/'+file,source=out/file)
progress=(repo/'PROGRESS.md').read_text()
start=progress.index('## Current status');end=progress.index('## Integration update',start)
current='''## Current status
The external-driver navigation pipeline was deployed to the physical Jetson at
8077be6 with Wenqian's local driver/viewer commit 9bee692 preserved. The separate
overlay built; 26 offline tests and the required domain-89 cloud-input middleware
test passed. Real radar clouds/processed output run near 10 Hz and occupancy near
5 Hz. Earlier recordings are not a surveyed empty-scene baseline.

The final top-plate configuration now has an operator-surveyed mount of
(0.150, 0.060, 0.190) m from base_footprint, nominal zero angles, translation
uncertainty +/- 1-2 cm and unmeasured visual angle uncertainty. A phased stationary
physical experiment recorded clean empty, foil/marker/boxes present, boxes-only,
and all-added-objects-removed conditions. The two target-area map cells stayed
occupied with boxes retained, then expired to unknown 1.529/1.639 s after their
last fresh evidence when boxes were removed, with acquisition continuing.

Mixed extended-target returns do not establish isolated foil accuracy: stable
forward groups were near 1.061 and 1.233 m versus a 1.150 m recessed center, with
elevation residuals and support/marker ambiguity. Detailed results, plots, limits,
and the explicit mount override are in
[the physical report](docs/TOP_PLATE_EXPERIMENT_2026-11-08.md).

No robot motion was commanded. Mount security, spatial calibration across
multiple positions, physical stopping, full Nav2 actions, dual-radar control and
radar-only localization remain unverified. Secure/recheck the mount and use an
unchanged-support surveyed reflector experiment before movement validation.

'''
progress=progress[:start]+current+progress[end:]
progress+='''
### 2026-11-08 — Physical Jetson integration and top-plate experiment
- Preserved deployed driver 9bee692 and all earlier artifacts; deployed navigation
  8077be6 to a separate overlay. Build, 26 offline tests and required middleware
  test passed. The earlier input-stop measurement gave stale health at 0.547 s
  and all-map expiry at 1.688 s; it was not physical reflector removal.
- After the radar moved to the third plate, obtained new operator measurements
  (0.150,0.060,0.190) m with nominal zero angles. Preserved old calibration and
  supplied a separate mount_file to the existing driver; one mount TF publisher
  verified. Plate security for movement was explicitly not assumed.
- Honored the operator's absent-scene correction before a fresh 30 s baseline.
  Added boxes/foil/attached marker afterward, then removed foil+marker together,
  retained boxes for a separate phase, and finally removed boxes. Entire session
  recorded without motor/control launches or movement commands.
- Stable source/processed output ~10 Hz, maps ~5 Hz, no stale physical-phase
  health. ROI returns: 0/301 baseline frames, 301/301 full-assembly frames,
  370/370 boxes-only frames, 0/394 final absent frames. Two map cells remained
  occupied in every boxes-only map; after final clearing actual bag values became
  unknown 1.529/1.639 s after last fresh evidence, with no later recurrence.
- Two spatial modes near (1.061,0.060,0.092) and (1.233,0.060,0.061) m. Their
  recessed-center residuals are not point-target sensor error. Do not interpret
  the between-modes pooled median as millimeter accuracy. Supports, attached
  marker, extended foil surface, survey/tilt uncertainty and multipath remain
  confounders. Exact removal seconds were not observed; report evidence-to-expiry.
- Saved finalized 285.9 MiB / 1,236.054 s bag, full metrics/logs and plots under
  ~/radar_integration_artifacts/top_plate_20261108T1715. Added compact
  results, mount reference and reproducible analysis scripts to this repository.
  All experiment processes stopped; no movement validation claimed.
'''
put('PROGRESS.md',progress)
manifest=dict(runtime_navigation_revision='8077be6a5c1cbf996d914daf03203b3f5c6771ed',driver_revision='9bee6926c19a846af50e3197726adbf625b8291b',publication_files=[str(f.relative_to(stage)) for f in sorted(stage.rglob('*')) if f.is_file()],artifact_root=str(out))
(out/'publication_manifest.json').write_text(json.dumps(manifest,indent=2)+'\n')
print(json.dumps(manifest,indent=2))
