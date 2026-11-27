#!/usr/bin/env python3
"""Analyze synchronized four-channel hydrophone recordings without ROS."""
import argparse
import json
from pathlib import Path
import sys
import numpy as np
from scipy.io import wavfile

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'src/auv_autonomy'))
from auv_autonomy.acoustics import detect_bearing


def main():
    parser=argparse.ArgumentParser();parser.add_argument('wav');parser.add_argument('--output')
    args=parser.parse_args();rate,data=wavfile.read(args.wav)
    if data.ndim!=2 or data.shape[1]!=4:raise ValueError('Need four synchronized channels, in calibration order')
    if rate<96000:raise ValueError('45 kHz acquisition needs a sample rate above 93 kHz; nominal profile uses 192 kHz')
    data=data.astype(np.float64).T
    frames=[];size=int(.026*rate)
    for start in range(0,max(1,data.shape[1]-size+1),max(1,int(.005*rate))):
        pcm=data[:,start:start+size]
        if pcm.shape[1]<size:break
        bearing=detect_bearing(pcm,rate)
        if bearing.valid:
            frames.append({'time_s':start/rate,'frequency_hz':bearing.frequency,'snr_db':bearing.snr,
                'bearing_body_deg':float(np.degrees(np.arctan2(bearing.direction[1],bearing.direction[0]))),
                'direction_body':bearing.direction.tolist(),'angular_std_rad':bearing.sigma})
    out={'input':args.wav,'sample_rate':rate,'detections':frames,
         'note':'Bearing only; no distance from frequency. Array geometry and channel phase must match calibration.'}
    text=json.dumps(out,indent=2)
    if args.output:Path(args.output).write_text(text+'\n')
    print(text)


if __name__=='__main__':main()
