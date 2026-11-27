# Colour after YOLO — records of docs/VALIDATION.md §4.4

Labelled simulator views (tools: `scripts/colour_dataset/`). Layouts 101–104 were used to fit the
models, 201–204 were held out; 204 was rendered after the method was final and evaluated once.

| File | Content |
|---|---|
| `heldout_201_204_report.txt` | final method (water model in water, no-water model on the bare render) on layout 204 alone, on 201–204, and the v3.1 hue votes on the same boxes; every wrong colour and every coloured box on no task object |
| `heldout_201_203_report.txt` | the same for 201–203 (the black-band rule was added after these results) |
| `per_layout_20X.txt` | per layout: water views, bare-render views, v3.1 method (with the views skipped because their picture did not match the pose label) |
| `cross_validation_101_104.txt` | leave-one-layout-out on the fitting layouts, final rule, with the wrong colours |
| `feature_variants_cross_validation.txt` | the same boxes with the earlier features (A), + the flare edge rule (B), + the seam-tolerant width (C, shipped before the black-band rule) |
| `rod_colour_v312.txt`, `rod_colour_v31.txt` | golf-ball rod colour (task perception), new and v3.1; `none` = bright blobs not on a flare top |
| `yolo_recall_201_204.txt` | share of visible task objects that the supplied YOLO boxes at all, per water and distance |

Report lines: `correct` / `unknown` / `WRONG` are shares of the boxes on task objects;
`wrong-of-decided` = wrong / (correct + wrong).
