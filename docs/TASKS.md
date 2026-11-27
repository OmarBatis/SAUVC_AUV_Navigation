# Task execution: acoustics, drum choice, flares, communication, surfacing, qualification

All decisions below use sensor data only (cameras, sonar, hydrophones, IMU,
depth, claw feedback, modem frames). The simulator's layout, the pinger drum
and the flare order are never given to the vehicle software.

## Pinger and drum selection

* Pinger model (rulebook §9.2: RJE ULB-362B/45; manufacturer manual): 45 kHz
  ± 1 kHz, pulse ≥ 9 ms, 1 pulse/s, ≥ 160.5 dB re 1 µPa @ 1 m. The simulator draws
  the frequency per layout in 45 kHz ± 0.9 kHz and synthesizes four-channel
  192 kHz PCM with propagation delay, surface/floor image-source multipath,
  noise, optional in-band / out-of-band interferers and dropouts.
* Detection (`acoustics.detect_bearing`): spectral peak searched in
  43.5–46.5 kHz (covers the ± 1 kHz tolerance), SNR ≥ 8 dB against the ± 12 kHz
  neighbourhood, ± 2.5 kHz band-pass around the peak, burst ≥ 4 ms (rejects
  clicks and continuous tones), phase/TDOA in a 0.25 ms window just after the
  onset (direct path before echoes) on a 12 mm orthogonal array → unit bearing
  in `base_link`. The baselines are below half a wavelength at 46.5 kHz (no
  phase ambiguity across the tolerance).
* Association (`acoustics.BearingAssociation`): every bearing (with the pose at
  its time) is compared with every mapped RED drum track; the marginal
  likelihood of an "unmapped" source is integrated over the target-zone prior
  (8 × 2 m mat + 1.5 m margin, minus 0.6 m around mapped drums). Output:
  posterior per drum track, `unmapped` probability, `ambiguous` flag.
* `SELECT_DRUM` commits only when p ≥ 0.8, margin to the second ≥ 0.35 and not
  ambiguous; meanwhile the vehicle surveys along the mat to map the drums and
  gain bearing diversity. Timeout fallback (150 s): the blue drum (30 pts,
  visually unique), else the nearest red drum (10 pts) — logged as a fallback.

## Flares (§9.4)

* Order: received only through `comms_receiver` (frame `$SAUVC,ORDER,R-B-Y*hh`),
  used only after the Navigation task. All six permutations are valid and tested.
  Without a valid order the plan is nearest-first and the order bonus is not
  claimed. A later order replaces the accepted one only after two identical
  valid frames.
* Per flare: `FLARE_SEARCH` (a confirmed track of that colour, or a golf ball on
  a rod of that colour; otherwise a viewpoint tour over the flare band across the
  whole pool width — 2 × 4 viewpoints, turning in place at each so the front and
  back cameras sweep the horizon in a 10 s, 190° turn; 240 s, the time manager may end it earlier). During the tour, uncoloured flare
  tracks within 6 m are visited at 1.3 m to read the golf ball's rod colour —
  except poorly localized ones (σ > 0.5 m), tracks at a flare already dealt with,
  uncoloured duplicates of a coloured track, and positions already checked;
  tracks labelled with another colour (a possibly misread rod) only after a full
  tour. (In one run the whole search time went into visiting a far-range ghost, the
  knocked yellow flare and the blue flare.) A flare found through its golf ball
  is placed at the mapped rod the ball sightings sit on (ray within max(0.2 m,
  10 % of the range) of the rod axis; the rod is ranged to a few cm, the few-pixel
  ball only to ±30 %), else at the median of the sightings — never at one
  sighting. → `FLARE_APPROACH` (standoff 0.95 m from the axis, yaw along the
  approach, hull centre 4 cm above the golf ball; the position follows the
  coloured track, or the uncoloured rod track identified by the ball; a target is
  rejected as a misread rod only after ≥ 3 distinct golf-ball sightings of another
  rod colour at its top, more than twice the sightings of its own colour) →
  `FLARE_BUMP` (0.10 m/s stroke; contact permission for THIS flare only: its
  coloured track or its identified rod track (by id), its golf ball and its own
  sonar echoes are not obstacles; every other object still is). The stroke runs
  until the front face is 0.06 m + 2σ (≤ 0.25 m) past the estimated rod axis, σ
  being the flare position sigma along the approach plus the vehicle drift since
  the rod was last ranged, or until the hull stalls against the rod (< 3 cm of
  progress in 2.5 s), or — once the front has reached the rod (≤ 0.15 m) — the
  ball, seen on top during the stroke, has been out of sight for 1.5 s while
  viewable and not seen anywhere on the flare bearing → `FLARE_CONFIRM`: the
  vehicle backs straight off to ~1 m, keeping the contact permission for this
  flare (it is still touching the rod; without the permission it "escaped"
  sideways and lost sight of the flare top). A golf ball counts as "on top" when
  its camera ray passes the expected top (docs/PERCEPTION.md), and as "still on
  its rod" when its ray passes within 0.25 m of the rod axis at the top's height
  (± 0.15 m) at any range (a knocked ball lies on the floor, ~0.8 m lower). 4 such
  sightings → the flare is re-located from them and bumped again (2 retries);
  viewable (top in the front camera's view at 0.6–2.5 m) but not seen anywhere on
  the bearing for 2 s → "no longer on top", claimed (`completed`) only if the ball
  had been seen on that flare top before the bump AND the stroke reached the rod
  (front within 0.15 m of the axis, or stopped by it); otherwise the result is
  recorded as `unverified` and not claimed → `FLARE_RETREAT`. (Mission run int20
  claimed a flare that the referee did not count: the flare had been placed 0.6 m
  short from one golf-ball sighting and the stroke never reached it.)
* The orange flare is never contact-permitted; it is an obstacle with its own
  ranging uncertainty at every distance (planner `semantic_obstacles`).

## Communication (§10.4)

`sim_topside_modem` stands for the team's top-side equipment: it releases the
order only after the referee's navigation event (plus an 8 s team delay),
repeats the frame every 4 s over a link model with range-dependent loss,
latency and occasional corruption, and logs every transmission. On the vehicle
a modem driver publishes received raw frames on `/comms/modem_rx`. The operator
queues an order on the top-side with

    ros2 run auv_autonomy send_flare_order R-B-Y

which publishes on `/comms/topside_tx` (in simulation `comms_mode:=manual`
makes the top-side modem transmit only operator-queued orders; on the real
top-side a modem driver must subscribe to that topic and transmit the frame).

## Surfacing (§9.5)

`GOTO_SQUARE` (arena prior region, search spiral; entered `ALIGN_SQUARE` on a
front-camera template fit of ≥ 2 markers) → `ALIGN_SQUARE` → `ASCEND_SQUARE`
(climb in 10 cm steps while staying within 0.5 m of the centre; the inner clear
width 1.95 m minus the 0.72 m hull diagonal leaves that margin; only up-camera
estimates are used) → `FINISHED`.

During `ALIGN_SQUARE` the square estimate is the median of the last 8
template fits, so one wrong fit cannot move the target.
`ALIGN_SQUARE` works in two phases because in the shallow end (floor ≈ 1.23 m)
the up camera (100° × 84°) sees no marker from below the centre: the nearest
markers are 1 m away and only ~0.35 m above the camera. (1) The vehicle puts the
up camera under the nearest mid-side marker of the current estimate (kept as a fixed offset from the
estimated centre), at cruise depth + 0.15 m where the floor allows (stowed claw ≥ 0.20 m above the
measured floor, hull top ≥ 0.11 m below the markers); a marker seen there
corrects the estimate's centre with the estimate's size and yaw (translation
only, nearest template marker within 0.35 m; `refine_square_centre`). If no
marker appears within 4 s, the point is moved 0.25 m in and then 0.25 m out
along the edge normal (front-camera fits tend to place the square slightly too
near), then the next mid-side marker is tried. (2) It moves
to the corrected centre on odometry and ascends only if it is within 0.12 m of
it and has travelled ≤ 1.6 m since the up-camera fix.

If the square is not aligned in time: `SURFACE` (5 pts) at a point clear of the
square frame — in place if the hull is ≥ circumscribed radius + 0.20 m + 2σ
from the frame, at the square centre if the vehicle is inside the frame,
otherwise just outside it. If the depth does not decrease by 0.03 m within 8 s
at that point (something overhead), the vehicle side-steps 1.2 m (away from the
square) and retries, up to 3 times. (In one development run the vehicle had
timed out under the frame corner and was stuck under the tube.) The depth
controller never commands a depth above the surface before the final ascent.

## Time management, e-stop, abort, fresh attempt (§9.6–§9.8, §11.4)

* Budget: 840 s of the 900 s game. In every task state the FSM keeps a reserve
  `distance_to_square / 0.30 m/s + 60 s`; when the remaining time drops below
  it, the vehicle goes to the square; below 25 s it surfaces where it is.
* `/mission/estop` (Bool, true): controller output latched to zero, claw held;
  `/mission/estop false` + `/mission/start` resumes. The physical kill switch is
  separate hardware (docs/HARDWARE_INTERFACE.md).
* `/mission/abort`: surface now (qualification: hold submerged).
* `/mission/reset`: fresh attempt — new FSM, cleared maps; the vehicle must be
  returned to the start zone, then `/mission/start`.
* Mission-logic fault: an exception inside the mission FSM does not stop the
  planner node; it is logged with its traceback and published
  (`/planner/events` `fsm_exception`), the vehicle holds position at its depth,
  and if the fault persists for 3 s it surfaces (fail-safe). The mission runner
  counts these events (`fsm_exceptions`).

## Qualification (§7, §8.1)

`profile:=qualification`: dive at the 1 m start-line wall, find the hanging
gate (orange post keypoints or sonar post pair), align, cross until the
back-most point is 0.25 m past the plane, U-turn on the far side with the
footprint clear of walls and gate, re-align, cross back; then hold submerged
(`Q_DONE`). Never surfaces; abort holds submerged.

## Navigation demonstration

`profile:=navigation_demo` runs the same routing (gate, drum standoff, zone
exit, return above the drum, flare standoffs, square) with no physical task
actions and never reports a deployment, grasp or dislodged golf ball.

## v3.1 changes to task execution

* **Gate**: the search sweeps the heading ±34° (16 s period) while moving along the
  prior line, because the gate may stand anywhere on its line and is detectable only
  within ~7 m in pool water. The gate normal from the post keypoints is replaced by
  the pool axis when it deviates by more than 15° (rule: the line is parallel to the
  pool side). At the 1.6 m standoff the detector may stop reporting the gate (it
  fills the image); a gate measured ≥ 4 times (structural PnP) is then crossed on its mapped geometry
  after 6 s (completion still measured: rear of hull 0.25 m past the plane).
* **Flares, safety first**: (1) a flare-coloured track short of the gate plane is
  never a task flare (the orange flare, which aborts the attempt, stands before the
  gate and can read red under water); (2) the localizer relabels flares by size
  (orange 1.5 m vs task 0.84 m); (3) no contact unless the golf ball has been seen on
  the flare top in ≥ 2 frames at the standoff (8 s wait, otherwise the flare is
  skipped without contact). The order bonus is attempted only with a received order.
* **Order link on the vehicle**: the hydrophone board decodes a 38 kHz on/off-keyed
  text link from the starting zone (ACOUSTICS_HARDWARE.md) and publishes the lines
  on `/comms/modem_rx`; `comms_receiver` is unchanged.
* **Surfacing Square** prior moved to the Figure-5 position (5.5–8.5 m from the start
  side, beside the orange band, near a side wall): `arena_surfacing_square_xy: [6.35, 5.4]`.
