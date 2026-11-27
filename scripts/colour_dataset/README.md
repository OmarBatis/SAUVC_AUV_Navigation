# Labelled simulator views for the colour step after YOLO

These tools built the dataset and ran the measurements of docs/VALIDATION.md §4.4. Simulation
truth (the layout) is used only to label and score boxes, never by the colour step.

Requirements: the workspace built (`bash scripts/build_autonomy.sh`) and sourced, Gazebo
Harmonic with the gz-transport Python bindings, `ultralytics` (as for the detector). The
dataset itself (≈ 5 GB for 8 layouts) is not in the archive; rebuilding one layout takes
5–40 min of rendering and 5–10 min of preparation on 2 CPU cores.

```bash
DS=~/colour_ds
# 1. Render: one headless Gazebo, the static robot teleported to ~300 poses facing the task objects
#    (0.5-20 m, several headings / depths); 800x600 renders + labels_sSEED.json (pose, projected boxes)
python3 scripts/colour_dataset/colour_dataset.py $DS/s101 101 3
# 2. Water variants (underwater_optics: 400x300 clear / pool x2 / turbid / dim, 800x600 pool) + YOLO boxes
python3 scripts/colour_dataset/colour_eval.py prepare $DS 101
# 3. Colour evidence of every scored box (object_detection.colour.water_evidence)
python3 scripts/colour_dataset/colour_fit.py dump $DS 101
# 4. Models (as shipped: layouts 101-104) and the leave-one-layout-out check
python3 scripts/colour_dataset/colour_fit.py fit $DS 101,102,103,104 colour_model.json
python3 scripts/colour_dataset/colour_fit.py fit $DS 101,102,103,104 colour_model_no_water.json clear
python3 scripts/colour_dataset/colour_fit.py loso $DS 101,102,103,104
# 5. Held-out layouts through the production code path (ColourClassifier), old method for comparison
PROFILES=pool,turbid,dim ROWS_OUT=rows_water_201.json python3 scripts/colour_dataset/colour_eval.py evaluate $DS water:colour_model.json 201
PROFILES=clear ROWS_OUT=rows_clear_201.json python3 scripts/colour_dataset/colour_eval.py evaluate $DS water:colour_model_no_water.json 201
python3 scripts/colour_dataset/colour_eval.py evaluate $DS current 201
# golf-ball rod colour (task perception), detector recall, unit-test fixtures
PROFILES=pool,turbid,dim python3 scripts/colour_dataset/rod_colour_eval.py $DS water:colour_model.json 201 202
python3 scripts/colour_dataset/yolo_recall.py $DS 201 202
python3 scripts/colour_dataset/colour_fixtures.py $DS detector_update_tests/data/colour_views 201 202 203
```

How a box is scored (`colour_eval.py`): it belongs to the same-shape object it overlaps (flare:
centre within tolerance, ≥ 50 % vertical overlap, 0.5–2× its height; drum: IoU ≥ 0.3);
ambiguous, occluded and gate-overlapping boxes are skipped; a box on no task object should get
no colour. Views whose picture does not match their pose label (the renderer occasionally kept
the previous pose's picture) are found from geometry and pixels (`stale_views`) and skipped.

For a REAL pool use `scripts/collect_colour_samples.py`, `scripts/fit_colour_model.py` and
`scripts/check_colour_model.py` instead (docs/CALIBRATION.md §4).
