#!/usr/bin/env python3
"""View annotated camera images on a ROS graph with the automatic viewer disabled."""
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'src/auv_autonomy'))
from auv_autonomy.detection_viewer import main


if __name__ == '__main__':
    main()
