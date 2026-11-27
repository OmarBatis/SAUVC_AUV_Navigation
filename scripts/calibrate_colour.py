#!/usr/bin/env python3
"""Estimate one HSV hue band from an actual object ROI; repeat for each colour."""
import argparse
import hashlib
import json
from pathlib import Path
import sys
import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/"src/object_detection_auv"))
from object_detection.colour import ColourClassifier


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--image",required=True)
    parser.add_argument("--label",choices=["red","orange","yellow","blue","green"],required=True)
    parser.add_argument("--roi",help="x,y,width,height; otherwise select with the mouse")
    parser.add_argument("--config",default=None)
    parser.add_argument("--output",required=True)
    args = parser.parse_args()
    image = cv2.imread(args.image)
    if image is None:
        raise FileNotFoundError(args.image)
    if args.roi:
        x,y,w,h = map(int,args.roi.split(","))
    else:
        x,y,w,h = map(int,cv2.selectROI("Select object colour only",image))
        cv2.destroyAllWindows()
    if x<0 or y<0 or w<2 or h<2 or x+w>image.shape[1] or y+h>image.shape[0]:
        raise ValueError("Invalid ROI")
    hsv = cv2.cvtColor(image[y:y+h,x:x+w],cv2.COLOR_BGR2HSV).reshape(-1,3)
    samples = hsv[(hsv[:,1]>40)&(hsv[:,2]>25)]
    if len(samples)<12:
        raise ValueError("Insufficient chromatic pixels")
    angles = samples[:,0].astype(float)*2*np.pi/180
    center = np.angle(np.exp(1j*angles).mean())*180/(2*np.pi)%180
    relative = (samples[:,0].astype(float)-center+90)%180-90
    low,high = np.percentile(relative,[2,98])
    if high-low>35:
        raise ValueError("ROI contains too broad a hue mixture; select the object surface more tightly")
    lo,hi = (int(np.floor(center+low))-2)%180,(int(np.ceil(center+high))+2)%180
    ranges = [[lo,hi]] if lo<=hi else [[0,hi],[lo,179]]
    config = ColourClassifier(args.config).config
    # Reject overlapping categories rather than making red/orange ambiguous.
    occupied = {v for a,b in ranges for v in range(a,b+1)}
    for colour,bands in config["hue_ranges"].items():
        if colour==args.label:
            continue
        other = {v for a,b in bands for v in range(a,b+1)}
        if occupied&other:
            raise ValueError("Proposed hue band overlaps "+colour+"; refine ROI or review the calibration file")
    config["hue_ranges"][args.label] = ranges
    config.setdefault("calibration_samples",{})[args.label] = {
        "image_sha256":hashlib.sha256(Path(args.image).read_bytes()).hexdigest(),
        "roi":[x,y,w,h],"chromatic_pixels":len(samples),"hue_ranges":ranges}
    Path(args.output).write_text(json.dumps(config,indent=2)+"\n")
    print(json.dumps({"label":args.label,"hue_ranges":ranges,"pixels":len(samples)}))


if __name__=="__main__":
    main()
