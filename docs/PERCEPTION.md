# Perception: detection, colour, ranging, ball and task perception

## Three-shape detector + OpenCV colour (`three_camera_detector`)

* Model: `object_detection/weights/shape3_from_best4.torchscript` (also ONNX).
  It is a **conversion** of the supplied `best_4.pt` (7 colour-specific classes)
  to exactly **three shape outputs — 0 Flare, 1 Gate, 2 Drum** — by taking the
  per-anchor maximum of the source scores within each shape before NMS
  (`models3/MODEL_CARD.json`). No new training was done; the internal layers
  that were trained on colour classes are retained. The weights are therefore
  not a native three-class model.
* Colour is decided **separately** from the pixels of each box, never from the source
  checkpoint's colour labels. Default since v3.1.2: `colour_method: water_contrast` — the
  object compared with the water beside it, with a fitted model and an explicit "unknown"
  (next section; measured on held-out labelled views: 0.08 % wrong colours vs 8.7 % for the
  v3.1 hue votes). `colour_method: hue_ranges` keeps the v3.1 OpenCV hue votes (foreground HSV
  evidence, background suppression; thresholds in `config/colour.json`), described below. Either
  way an undecided colour stays `flare` / `drum` (generic) and is not given a task identity, and
  a colour must repeat in 2 frames (`stable_frames`) before it is used.
* Thin task flares: a 1.6 cm rod is 1–3 px wide at 1.5–4 m (400 × 300). In
  v2.4 the dark-blue lane line and wall behind a rod dominated the box and turned
  yellow and red rods into "blue". v3.0 takes a flare's colour evidence from
  thin vertical structure only — pixels that differ from both horizontal
  neighbours 3 px away by 12 Lab units more than those neighbours differ from
  each other (lane lines, walls and gradients cancel) — and falls back to the
  original foreground test for wide objects (the 15 cm orange flare). The option
  (`thin_flare_evidence`) is enabled by the advanced detector node only; the
  original simulator mode keeps its previous colour behaviour. On rendered
  frames of the yellow, blue and red flares at 1.5–4 m: 12 of 13 boxes correct,
  1 (red at 4 m) "unknown", none wrong (previously 4 correct, 9 unknown on the
  same frames, and wrong "blue" tracks in the mission runs). Not validated on real footage.
* Accuracy on real images: **not measured** (no labelled pool footage). On labelled
  SIMULATOR views (docs/VALIDATION.md §4.4) the colour step was measured box by box, and the
  detector's recall per object, water and distance (it rarely boxes blue objects in the
  simulated water: blue drum ~1 %, blue flare 16 % of visible views in pool water). Mission runs
  measure map-level performance (docs/VALIDATION.md §4). Refit the colour model with real
  footage (docs/CALIBRATION.md §4) before pool use.
* Scheduling: front / back / down cameras share one inference budget
  (`detector_total_rate`, 12 Hz default, 5 Hz in the CI camera profile); the
  camera requested by the mission state gets priority, the back camera while
  reversing. Per-camera
  processing stamps are published on `/perception/heartbeat` and enter the
  planner's latency budget.

## Metric ranging (`metric_localizer`)

| Object | Method | Uncertainty |
|---|---|---|
| Gate | structural keypoints of both posts and the top bar → PnP with the 1.50 × 1.50 m model; or sonar post pair (two thin returns 1.54 m apart) | PnP reprojection + sonar range noise |
| Drum (side view) | **floor contact**: the box bottom edge is the drum's nearest base point on the floor plane measured by the bottom ranges; fused with the **known 0.60 m width** cue | near-side σ (see below) |
| Flare rods | floor contact + known height (the 1.6 cm rod width is not resolvable) | near-side σ |
| Orange flare | floor contact + known width (15 cm) + known height | near-side σ |
| Drum (from above) | `task_perception` traces the outer boundary of the red/blue region, drops points on the image border, fits a circle (Kåsa, robust refit, ≥ 110° of arc), and uses the **known rim diameter**: depth `Z = f·0.30/r_px` on the rim plane | from the circle-fit covariance |

Monocular range errors are asymmetric: a contact point near the horizon or a
width of a few pixels can be much farther, rarely much nearer. The reported σ is
therefore the **near-side spread**: the root-sum-square of the range reductions
produced by perturbing each input by one standard deviation toward a nearer
object (box edge 1.5 px, floor offset 2 cm, floor slope 1.5°); 2σ below the
estimate is the nearest plausible position, which is what the collision check
needs. Estimates beyond 10 m are refused. Checked on synthetic geometry with the
same input noise (`scripts/benchmark_components.py`, docs/VALIDATION.md): the
true range is nearer than the 2σ bound in a few percent of the samples. (The
first v3.0 version halved every perturbation; the benchmark showed the bound
violated in 6–31 % of the samples, and the inconsistent σ also mis-weighted the
fusion with the known-width cue.)

Tracks: one-to-one, class-aware association with covariance intersection
(trace-based weight, so an imprecise observation moves a precise track only a
little instead of inflating its covariance). Tentative tracks (< 3 hits) expire
after 4 s; confirmed tracks persist for the run (600 s) because the props are
static. An observation whose σxy exceeds 1.5 m — typically a range whose two
cues disagree, kept at the nearer value with the covariance widened to cover
the disagreement — neither starts nor confirms a track (it is still published
as a relative measurement); without this, three such frames of the orange
flare seen 13 m behind the vehicle became a confirmed obstacle with σ ≈ 4 m
whose 2σ inflation enclosed the vehicle. The association gate includes the
vehicle's own covariance growth since a track was last updated, so drift does
not spawn duplicates.

## Ball and task perception (`task_perception`, independent of the detector)

* **Payload ball** (team-supplied, Ø 4.0 cm, magenta — the colour is a
  calibration parameter): HSV blob + circle fit in the down camera; metric
  position on the measured floor / drum-floor plane; context `in_claw` when it
  coincides with the projected tool point. Whether a ball lies inside the
  selected drum is decided by the mission FSM against the overhead rim fit from
  the SAME frame (relative evidence, independent of odometry).
* **Golf balls** on flare tops: bright, unsaturated blob with a coloured rod
  strip directly below (red / yellow / blue; `unknown` when the 1–3 px rod gives
  no colour). Since v3.1.2 the rod colour comes from the same water-relative model as the
  detector's colours (a virtual flare box below the ball, raw frame); held-out views 201–204,
  balls on yellow / blue / red rods in water: 356 / 368 / 402 right, 0 / 8 / 0 wrong of
  417 / 415 / 441 (v3.1 hue votes on the grey-world frame: 2 / 48 / 438 right, 52 / 32 / 0
  wrong; docs/VALIDATION.md §4.4). White
  tubes of the Surfacing Square are rejected because no coloured rod is found under them. Used to confirm that a flare's ball fell and
  as an extra obstacle marker for thin rods. A 4.3 cm ball spans only a few
  pixels: its size-based range is poor (a rendered approach showed ~17 %
  overestimate at 1.3 m) while its bearing is precise, so the mission FSM
  matches a ball to a flare top by its camera RAY (the planner attaches the
  camera centre at the image time): the ray must pass within max(0.12 m, 8 %
  of the range) of the expected top, with the size range within 0.5–2×.
* **Target mat**: fraction of green pixels inside the projected (inflated)
  hull footprint — direct evidence for the zone-exit check.
* **Surfacing Square**: blue marker blobs in the up camera (front camera when
  far) projected onto the marker plane 0.30 m below the surface; an 8-marker
  2 × 2 m template is fitted (≥ 2 markers; 2 only with a previous estimate).
  Marker blobs must (a) be blue but below the saturation of the pool paint (the
  walls and lane lines render fully saturated; with the original threshold the
  far wall band swallowed the far markers and its fragmented top edge produced
  runs of false "markers" 4 cm apart), (b) have the apparent size of a marker
  (0.08 × 0.12 m cylinder) at the range given by the plane intersection
  (0.4–2.5×), and (c) be ≥ 0.30 m from each other (`marker_points`). With one
  marker in view (up camera below a marker), the previous estimate's centre is
  corrected by translation (`refine_square_centre`, nearest template marker
  within 0.35 m).
* **Overhead drums** (above): used for the drop/grasp visual servo and fused
  into the map.

## Visual alignment camera → tool

The claw's tool point (cage centre) is a fixed transform from `base_link`
(`vehicle.py`: stage axis at (−0.12, 0, −0.15) m, tool 5.5 cm below the stage
end). The down camera projects it into the image (`project_tool`) so the ball
in the claw, the drum rim and the tool point are compared in the same frame.
Alignment errors are computed in `base_link` from the overhead rim fit or the
ball fix and servoed directly (no odometry in the loop). On hardware the
camera-to-tool transform must be measured (docs/CALIBRATION.md).

## Colour after YOLO (v3.1.2): the object against the water beside it

`colour_method: water_contrast` (default in `simulation.launch.py`, `robot.launch.py` and task
perception; `object_detection/colour.py`: `water_evidence`, `WaterColourModel`).

**Why it replaced the hue votes.** On labelled simulator views (§4.4 of docs/VALIDATION.md, the
same YOLO boxes for both methods) the v3.1 hue votes on the grey-world-balanced frame gave a
WRONG colour to 12 % of the task-object boxes in water: 52 % of the yellow-flare boxes were read
orange or red and 22 % of the orange-flare boxes red. Water removes red with distance, and grey
world pulls every hue of a frame dominated by cyan water toward orange/red; the same hue is
different paints at different distances, so no hue threshold fixes it.

**How it works.**
1. The RAW camera frame (no white balance, no grey world) is decoded to linear RGB, where the
   picture is a sum of light from the object and from the water in front of it.
2. For each row of the box (flare: 12–85 % of the box height — the rod, not the golf ball or the
   base; drum: 15–85 %) the water is the median of two side bands just outside the box (0.6 × box
   width for flares, 0.25 × for drums), with a robust noise estimate (median absolute deviation).
3. Object pixels — flare: in each row the pixel that differs most from that row's water (a 1.6 cm
   rod covers 1–3 px, often less than one; a sub-pixel rod still moves the pixel in the direction
   of its colour); drum: the pixels inside the inner ellipse that differ from the water.
4. Features: per channel the log ratio object / water (camera gain, exposure, white balance and
   light level cancel), the contrasts against the water, the colour of the water itself, the box
   size and, for flares, the width of the contrasting columns relative to the box height (the
   15 cm orange flare against the 1.6 cm task rods, which look alike in colour under water; one
   column of the orange flare's darker seam is bridged).
5. One Gaussian per class (flare: red, yellow, blue, orange, background; drum: red, blue,
   background) gives the posterior probabilities. A colour is reported only if its posterior is
   ≥ 0.95 and the contrast against the water is ≥ 2× the noise. The usual flare height
   cutoff is 12 % of the image height. The simulated orange navigation flare can be confirmed
   below that cutoff when three or more sleeve columns are resolved, both water strips are
   visible, and the contrast and orange posterior pass stricter thresholds.
   The classifier filters striped gate posts and pale supports with isolated blue
   markings from the flare results. A box near the image edge can use one water strip when
   the shaft is fully visible and the posterior is at least 0.98. An edge orange label also
   requires enough visible sleeve width. Ambiguous objects remain `unknown` with a reason
   in `/perception/colours` while the vehicle gathers more evidence.
6. Models: `object_detection/config/colour_model.json` (fitted on water views; the default) and
   `colour_model_no_water.json` (views with and without the water model; `simulation.launch.py`
   selects it for `water:=clear`, the bare Gazebo render, which no real camera produces). Both
   were fitted on simulator layouts 101–104 by `scripts/fit_colour_model.py`. **For a real pool,
   refit and check it** (docs/CALIBRATION.md §4: `collect_colour_samples.py`,
   `fit_colour_model.py`, `check_colour_model.py`); the detector logs which data its model was
   fitted on.

The V3 camera windows show `checking colour` while the detector gathers two
agreeing observations. If one frame is uncertain and still supports the same
track's colour, the next strong observation can confirm without restarting the
check. The viewer can show the last confirmed colour as `orange (recent)`
during that gap. The planner receives an uncoloured obstacle for the uncertain frame.

**Measured** (held-out layouts 201–204, never used for fitting; 8776 YOLO boxes on task objects;
the wrong colours are listed in docs/VALIDATION.md §4.4):

| | right | unknown | wrong |
|---|---|---|---|
| water_contrast, all views | 84.1 % | 15.8 % | **0.08 % (7)** |
| … in water (pool, dim, turbid; 5810) | 89.5 % | 10.4 % | 0.12 % (7) |
| … within 2 m, in water (1280) | 97.1 % | 2.9 % | 0 |
| … `water:=clear` render, no-water model (2966) | 73.5 % | 26.5 % | 0 |
| v3.1 hue votes + grey world, same boxes | 63.3 % | 28.0 % | 8.7 % (764) |

Seven wrong colours remain: four in turbid water at 2.4–4 m (yellow → red twice, orange → red,
orange → yellow), one red flare read orange at 5.2 m (in two water draws of the same view) and
one yellow flare read orange at 3.3 m. Orange ↔ task-flare mix-ups are caught downstream by the
flare size gate (below) when the floor contact is visible; colours must also repeat in 2 frames
and map tracks need 3 observations. Of 228 YOLO boxes on things that are not task objects, 6
still got a colour (two gate posts — the red one 3 m away in turbid water, the green/black one
at 1 m — and four small boxes on pool features) — v3.1: 59.

## v3.1: water, colour constancy, size gate

* **Grey-world colour constancy** (`object_detection/colour.py: gray_world`, enabled
  by `white_balance: gray_world` in the detector and the localizer): each frame's
  mid-tone pixels are scaled to an average grey (gains 0.6–3.0) before the HSV
  colour decision of `hue_ranges` and the gate-post keypoints (`water_contrast` reads the raw
  frame instead). The YOLO input stays the camera frame
  (balancing it reduced detections in tests). On water-degraded frames of the red
  flare at 1.5 and 2.5 m (3 seeds each): 6/6 correct with constancy vs. 1/6
  correct, 1 wrong ("blue") and 4 unknown without.
* **Temporal filtering**: per-camera colour tracks need 2 consistent frames; map
  tracks need 3 consistent observations before they are confirmed; track positions
  are merged by covariance intersection (no duplicates when odometry drifts).
* **Flare size gate** (`localizer_node.flare_by_size`): the height of a flare above
  its floor contact (`geometry.implied_upright_height`) separates the 1.5 m orange
  flare from the 0.84 m task flares regardless of the colour reading (> 1.17 m →
  orange, an "orange" box < 1.10 m → uncoloured flare). In a development run the
  orange flare, read as red under the simulated water, was relabelled orange and
  mapped 0.15 m from its true position.
* **v4.0.5 — gate proposals from the posts** (`object_detection/gate_colour.py`). In the
  50 × 25 m competition pool the frames are much darker, bluer and grainier than in the old
  small pool (long water paths to the far walls and the 2 m floor; auto-exposure raises the gain),
  and the learned detector scores the simulated gate at 0.01 (a real 2022 gate photo: 0.91), so
  the gate was never proposed. For the front and back cameras the pipeline now also proposes
  gates from the striped posts themselves: thin columns that differ from the water beside them
  (CIELab, window 1/16 of the image width) - the port post redder (a* up, red hue), the starboard
  post less blue (b* up, green hue) - paired like the gate (similar heights, feet level,
  0.35-1.3 post heights apart, inside the image). A proposal only opens a box (`source:
  colour_posts`, confidence 0.31-0.6); the localizer still needs both post colours and the
  structural PnP, now tried on the white-balanced frame and then on the camera frame itself (grey
  world amplifies chroma noise next to the dark green post). On the v4.0.4 screenshot frame: one
  box around the gate at 320 × 240 ... 800 × 600, pose 3.4 m ahead, 1.8 m left (sigma 0.12 m).
  Disable with `colour_gate_proposals: false` in `config/colour.json`.
* **v4.0.6 — gate fits:** `gate_keypoints` tries the HSV post bands, then contrast with the
  water beside each post (black end bands included); the localizer fits 4 points on the
  white-balanced frame, then the raw one, and when the feet are out of the image (camera above
  the top bar, or close) uses `gate_pose_from_tops`: both tops on the horizontal bar 1.54 m
  apart with gravity known give range, side and normal (sigma 4.5 % of range; needs the tops
  4 deg off the horizon). Gate boxes may touch the image bottom for this. Boxes associated with
  a fitted gate count as sightings. Diagnostics every 5 s on `/mission/fsm`: boxes, fits by
  kind, boxes without a fit and the failure reasons.
* **Detector under simulated water** (rendered gate, 3 water seeds, OLD pool): detected at
  3 and 7 m (conf ≈ 0.9), not at 9 or 12 m (clear renders: all distances); thin
  flares detected to ~4 m. The geometric safeguards in the FSM (gate axis prior,
  crossing on a mapped gate, golf ball required before contact, flares only beyond
  the gate) are there because the detector is the weakest link.
* Outputs per detection: bounding box, confidence, colour (with evidence and
  stability), bearing and range (ranging method + covariance) and the 3-D position
  in the base and odometry frames (`/perception/relative_targets`,
  `/perception/tracked_targets`).

## Simulator detections → real camera

The detector never sees simulator truth: in simulation it receives rendered frames
degraded by the water/camera model; on the vehicle it receives the UVC camera's
frames through the same topic. To transfer: (1) calibrate the cameras underwater
(intrinsics differ from air), (2) record pool footage, refit the colour model and check it on
footage it was not fitted on (docs/CALIBRATION.md §4), (3) fine-tune
the detector on real pool images plus renders passed through
`underwater_optics.WaterCamera` (labels can be generated automatically from the
simulator's geometry), (4) export to TensorRT on the Jetson and re-measure
latency (`/perception/heartbeat`).
