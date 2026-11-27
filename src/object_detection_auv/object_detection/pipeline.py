"""ROS-independent detector -> three shapes -> OpenCV colour pipeline."""
from dataclasses import asdict
import time
import cv2
import numpy as np
import torch
from ultralytics import YOLO
from .colour import SHAPES,ColourClassifier,TemporalColours,box_iou,shape_name,navigation_label,gray_world
from .gate_colour import colour_gate_proposals


class ShapeColourPipeline:
    def __init__(self, model_path, colour_config=None, confidence=.30, image_size=640,
                 device="cpu", cpu_threads=2):
        if str(device).lower()=="cpu":
            torch.set_num_threads(max(1,int(cpu_threads)))
            cv2.setNumThreads(max(1,int(cpu_threads)))
        self.model = YOLO(str(model_path),task="detect")
        self.mapping = {int(i):shape_name(name) for i,name in self.model.names.items()}
        if set(self.mapping.values())!=set(SHAPES):
            raise ValueError("Checkpoint does not contain Flare, Gate and Drum")
        self.classifier = ColourClassifier(colour_config)
        self.temporal = {}
        self.confidence,self.image_size,self.device = float(confidence),int(image_size),device

    def _detect(self, image, confidence):
        results = self.model.predict(image,conf=confidence,imgsz=self.image_size,
                                     device=self.device,verbose=False)
        proposals = []
        for result in results:
            for box in result.boxes:
                proposals.append({
                    "shape":self.mapping[int(box.cls[0].item())],
                    "confidence":float(box.conf[0].item()),
                    "bbox":[float(x) for x in box.xyxy[0].tolist()]})
        # Also supports the original seven-class checkpoints as an explicit
        # fallback. Suppress duplicate colour variants of the same shape.
        keep = []
        for shape in SHAPES:
            indices = [i for i,p in enumerate(proposals) if p["shape"]==shape]
            if not indices:
                continue
            boxes = [[proposals[i]["bbox"][0],proposals[i]["bbox"][1],
                      proposals[i]["bbox"][2]-proposals[i]["bbox"][0],
                      proposals[i]["bbox"][3]-proposals[i]["bbox"][1]] for i in indices]
            scores = [proposals[i]["confidence"] for i in indices]
            selected = cv2.dnn.NMSBoxes(boxes,scores,confidence,0.45)
            keep.extend(indices[int(k)] for k in np.asarray(selected).ravel())
        return [proposals[i] for i in sorted(keep,key=lambda i:proposals[i]["confidence"],reverse=True)]

    def process(self, image, camera="front", stamp=None):
        stamp = time.monotonic() if stamp is None else float(stamp)
        cfg = self.classifier.config
        limits = cfg.get("white_balance_limits", (0.6, 3.0))
        water_model = self.classifier.water_model is not None
        balance_input = cfg.get("balance_detector_input", False)
        balance_now = cfg.get("white_balance") == "gray_world" and (balance_input or not water_model)
        balanced = gray_world(image, limits)[0] if balance_now else image
        detector_input = balanced if balance_input else image
        proposals = self._detect(detector_input, self.confidence)
        if cfg.get("colour_gate_proposals", True) and camera in ("front", "back"):
            # The learned detector misses the simulated gate in the dark, blue, grainy frames of
            # the 50 m pool (score ~0.01, real-pool photo ~0.9): add gate boxes found from the
            # red/green striped posts themselves. The localizer's structural PnP still decides.
            learned = [p["bbox"] for p in proposals if p["shape"] == "Gate"]
            for gate in colour_gate_proposals(image):
                if not any(box_iou(gate["bbox"], box) > .3 for box in learned):
                    proposals.append({"shape": "Gate", "confidence": gate["confidence"], "bbox": gate["bbox"],
                                      "source": "colour_posts"})
        # The water-relative model measures the camera frame itself (it cancels the camera gains).
        colour_input = image if water_model else balanced
        evaluated = [(p, self.classifier.classify(colour_input, p["bbox"], p["shape"])) for p in proposals]
        accepted = [(p, colour) for p, colour in evaluated if not colour.structure]
        proposals = [p for p, _ in accepted]
        evidence = [colour for _, colour in accepted]
        primary_count = len(proposals)
        has_flare_colour = any(p["shape"] == "Flare" and colour.colour != "unknown"
                               for p, colour in zip(proposals, evidence))
        if (cfg.get("recover_blue_flares") and water_model
                and camera in ("front", "back") and not has_flare_colour):
            # Blue rods against blue water can be below the normal YOLO threshold.
            # Use a single white-balanced pass to propose boxes. The raw pixels
            # must still support blue, and a second observation must confirm it.
            corrected = balanced if balanced is not image else gray_world(image, limits)[0]
            if corrected is not detector_input:
                for candidate in self._detect(corrected, min(.09, self.confidence)):
                    if candidate["shape"] != "Flare" or any(
                            p["shape"] == "Flare" and box_iou(p["bbox"], candidate["bbox"]) > .45
                            for p in proposals):
                        continue
                    colour = self.classifier.classify(image, candidate["bbox"], "Flare")
                    if colour.colour == "blue":
                        proposals.append(candidate)
                        evidence.append(colour)
        if camera not in self.temporal:
            stable_frames = cfg["stable_frames"]
            if cfg.get("recover_blue_flares"):
                stable_frames = max(2, stable_frames)
            self.temporal[camera] = TemporalColours(stable_frames, cfg["track_max_age"],
                                                    bridge_uncertain=cfg.get("bridge_uncertain_colour", False))
        stable = self.temporal[camera].update([p["shape"] for p in proposals],
            [p["bbox"] for p in proposals],evidence,stamp)
        records = []
        for index, (proposal, colour) in enumerate(zip(proposals, stable)):
            if index >= primary_count and not colour.stable:
                continue
            record = dict(proposal)
            record.update(shape_id=SHAPES.index(proposal["shape"]),colour=asdict(colour),
                          navigation_label=navigation_label(proposal["shape"],colour.colour))
            records.append(record)
        return records


def draw_records(image, records):
    output = image.copy()
    palette = {"red":(30,30,240),"orange":(0,140,255),"yellow":(0,230,230),
               "blue":(255,80,30),"green":(40,220,40),"multicolour":(200,200,200),
               "unknown":(160,160,160)}
    for record in records:
        x0,y0,x1,y1 = map(lambda x:int(round(x)),record["bbox"])
        colour = record["colour"]["colour"]
        bgr = palette.get(colour,palette["unknown"])
        cv2.rectangle(output,(x0,y0),(x1,y1),bgr,2)
        label = f'{record["shape"]} | {colour} | {record["confidence"]:.2f}'
        cv2.putText(output,label,(x0,max(16,y0-6)),cv2.FONT_HERSHEY_SIMPLEX,.50,bgr,2)
    return output
