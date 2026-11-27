#!/usr/bin/env python3
"""Standalone image/video/webcam inference. No ROS installation is needed."""
import argparse
import json
from pathlib import Path
import sys
import time
import cv2

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/"src/object_detection_auv"))
from object_detection.pipeline import ShapeColourPipeline,draw_records


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--model",default=str(ROOT/"src/object_detection_auv/object_detection/models3/shape3_from_best4.torchscript"))
    parser.add_argument("--source",required=True,help="Image, video path, or integer webcam ID")
    parser.add_argument("--config",default=None)
    parser.add_argument("--colour-method", choices=("water_contrast", "hue_ranges"),
                        help="Colour classifier (default: water_contrast, unless set in --config)")
    parser.add_argument("--colour-model", help="Calibration JSON for water_contrast")
    parser.add_argument("--device",default="cpu")
    parser.add_argument("--conf",type=float,default=.30)
    parser.add_argument("--cpu-threads",type=int,default=2)
    parser.add_argument("--imgsz",type=int,default=640)
    parser.add_argument("--output",default=None,help="Annotated image or .mp4 video")
    parser.add_argument("--jsonl",default=None)
    parser.add_argument("--show",action="store_true")
    args = parser.parse_args()
    is_image = Path(args.source).suffix.lower() in (".jpg",".jpeg",".png",".bmp",".tif",".tiff",".webp")
    colour_config = json.loads(Path(args.config).expanduser().read_text()) if args.config else {}
    colour_config["method"] = args.colour_method or colour_config.get("method", "water_contrast")
    if args.colour_model:
        colour_config["model_path"] = str(Path(args.colour_model).expanduser())
    pipeline = ShapeColourPipeline(args.model,colour_config,args.conf,args.imgsz,args.device,args.cpu_threads)
    if is_image:
        # A still image has no temporal evidence; report pixel evidence directly.
        pipeline.classifier.config["stable_frames"] = 1
    log = open(args.jsonl,"w") if args.jsonl else None
    writer = None
    try:
        if is_image:
            image = cv2.imread(args.source)
            if image is None:
                raise FileNotFoundError(args.source)
            records = pipeline.process(image,stamp=0.)
            if args.output:
                if not cv2.imwrite(args.output,draw_records(image,records)):
                    raise RuntimeError("Unable to write output image")
            text = json.dumps({"frame":0,"objects":records})
            print(text)
            if log:
                log.write(text+"\n")
            return
        source = int(args.source) if args.source.isdigit() else args.source
        capture = cv2.VideoCapture(source)
        if not capture.isOpened():
            raise RuntimeError("Cannot open source: "+args.source)
        fps = capture.get(cv2.CAP_PROP_FPS)
        fps = fps if 1<fps<240 else 30.
        frame = 0
        while True:
            ok,image = capture.read()
            if not ok:
                break
            records = pipeline.process(image,stamp=time.monotonic() if isinstance(source,int) else frame/fps)
            rendered = draw_records(image,records)
            if args.output:
                if writer is None:
                    writer = cv2.VideoWriter(args.output,cv2.VideoWriter_fourcc(*"mp4v"),
                                             fps,(image.shape[1],image.shape[0]))
                    if not writer.isOpened():
                        raise RuntimeError("Unable to write output video")
                writer.write(rendered)
            if log:
                log.write(json.dumps({"frame":frame,"time_s":frame/fps,"objects":records})+"\n")
            if args.show:
                cv2.imshow("Three shapes + OpenCV colour",rendered)
                if cv2.waitKey(1)&255==27:
                    break
            frame += 1
        capture.release()
        print(json.dumps({"frames_processed":frame,"source":args.source}))
    finally:
        if writer:
            writer.release()
        if log:
            log.close()
        if args.show and not is_image:
            cv2.destroyAllWindows()


if __name__=="__main__":
    main()
