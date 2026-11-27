# Notices for the advanced stack

New source in `src/auv_autonomy`, `src/auv_gz_plugins`, `src/auv_nav_msgs`,
`scripts/` and `tests_autonomy/` is provided under Apache-2.0 (see
LICENSE_DETECTOR_UPDATE). The original project, its pool/robot models and the
pretrained detector weights keep their original notices and terms.

OpenVINS is vendored from rpng/open_vins commit
69488123ed9362dd44b6f28e7f4680abbff1442b and keeps its upstream GPL license; it
is optional and not built by default.

References used:
- SAUVC 2027 rulebook, version 2027.2.1 (updated 26 Oct 2026): https://sauvc.org/rulebook/
- RJE ULB-362 / ULB-362PL pinger manual: https://www.rjeint.com/wp-content/uploads/2017/01/ULB-362-ULB-362PL-Manual.pdf
- OpenVINS calibration notes: https://docs.openvins.com/gs-calibration.html
- OpenCV solvePnP: https://docs.opencv.org/4.x/d5/d1f/calib3d_solvePnP.html

All performance statements are limited to the scope reported in
docs/VALIDATION.md (simulation in this development environment). The analytical
sensor models and the simulated physics are approximations; no competition or
real-hardware performance is claimed.
