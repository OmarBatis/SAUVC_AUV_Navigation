"""Object-specific OpenCV colour evidence, with an explicit unknown result."""
from dataclasses import dataclass, field
import copy
import json
import math
from pathlib import Path
import cv2
import numpy as np


SHAPES = ("Flare", "Gate", "Drum")
DEFAULT_CONFIG = {
    "minimum_saturation": 55,
    "minimum_value": 25,
    "minimum_pixels": 12,
    "minimum_fraction": 0.03,
    "minimum_dominance": 0.60,
    "minimum_margin": 0.20,
    "background_lab_distance": 12.0,
    "stable_frames": 2,
    "track_max_age": 0.8,
    # Thin flare rods (1.6 cm: one to a few pixels at range) in front of structured
    # background (lane lines, walls, floor gradients): colour evidence comes from pixels
    # that differ from BOTH horizontal neighbours `thin_offset_px` away by `thin_contrast`
    # (Lab) more than those neighbours differ from each other.
    "thin_offset_px": 3,
    "thin_contrast": 12.0,
    # Off by default so the ORIGINAL simulator mode behaves exactly as before; the
    # advanced stack (auv_autonomy detector node) enables it.
    "thin_flare_evidence": False,
    # Underwater colour constancy before the hue decision: "gray_world" scales each
    # channel so the frame's mid-tone pixels average to grey (gains limited to
    # white_balance_limits). Water removes red with range, and a camera with fixed
    # white balance sees the whole pool cyan; without this a red rod at 1.5 m reads as
    # dark grey. "none" keeps the original behaviour (default for the original mode).
    "white_balance": "none",
    "white_balance_limits": [0.6, 3.0],
    # Also feed the balanced frame to the shape detector (off: the detector sees the
    # camera frame, like its training images).
    "balance_detector_input": False,
    # "hue_ranges": HSV hue votes (original behaviour). "water_contrast": colour relative to the
    # water beside the object with a fitted model (config/colour_model.json); see WaterColourModel.
    "method": "hue_ranges",
    "model_path": "",
    # OpenCV hue is 0..179. Gaps deliberately leave boundary hues uncertain.
    "hue_ranges": {
        "red": [[0, 8], [172, 179]],
        "orange": [[12, 23]],
        "yellow": [[26, 38]],
        "green": [[42, 85]],
        "blue": [[96, 135]],
    },
}


@dataclass
class ColourResult:
    colour: str = "unknown"
    evidence_score: float = 0.0
    support_pixels: int = 0
    foreground_fraction: float = 0.0
    fractions: dict = field(default_factory=dict)
    reason: str = ""
    track_id: int = 0
    stable: bool = False
    structure: bool = False
    recent_colour: str = ""


def shape_name(value):
    label = str(value).strip().lower().replace(" ", "_").replace("pail", "drum")
    if "flare" in label:
        return "Flare"
    if "drum" in label:
        return "Drum"
    if label == "gate":
        return "Gate"
    raise ValueError("Unsupported shape: " + str(value))


def navigation_label(shape, colour):
    if shape == "Gate":
        return "gate"
    allowed = ("red", "orange", "yellow", "blue") if shape == "Flare" else ("red", "blue")
    if colour not in allowed:
        return None
    return colour + "_" + shape.lower()


class ColourClassifier:
    def __init__(self, config=None):
        self.config = copy.deepcopy(DEFAULT_CONFIG)
        if isinstance(config, (str, Path)) and str(config):
            config = json.loads(Path(config).read_text())
        if config:
            self.config.update(config)
        self.config["minimum_pixels"] = int(self.config["minimum_pixels"])
        if self.config["minimum_pixels"] < 1:
            raise ValueError("minimum_pixels must be positive")
        self.water_model = None
        if self.config.get("method", "hue_ranges") == "water_contrast":
            path = self.config.get("model_path") or default_water_model_path()
            self.water_model = WaterColourModel(path)
        elif self.config.get("method", "hue_ranges") != "hue_ranges":
            raise ValueError("colour method must be hue_ranges or water_contrast")

    def _thin_structure(self, image, x0, y0, x1, y1):
        """Mask (box-sized) of thin vertical structure: pixel differs from both
        horizontal neighbours k px away more than they differ from each other."""
        k = max(1, int(self.config["thin_offset_px"]))
        iw = image.shape[1]
        xa, xb = max(0, x0-k), min(iw, x1+k)
        lab = cv2.cvtColor(image[y0:y1, xa:xb], cv2.COLOR_BGR2LAB).astype(np.float32)
        mask = np.zeros((y1-y0, xb-xa), bool)
        if lab.shape[1] > 2*k:
            c, l, r = lab[:, k:-k], lab[:, :-2*k], lab[:, 2*k:]
            response = np.minimum(_lab_distance(c, l), _lab_distance(c, r)) - _lab_distance(l, r)
            mask[:, k:-k] = response >= float(self.config["thin_contrast"])
        return mask[:, x0-xa:x0-xa+(x1-x0)]

    def classify(self, image, bbox, shape):
        """bbox is pixel xyxy; colour uses pixels, never the YOLO source label. With method
        water_contrast, `image` must be the camera frame itself (no white balance applied)."""
        if image is None or image.ndim != 3 or image.shape[2] != 3:
            raise ValueError("Expected a BGR image")
        if self.water_model is not None:
            return self.water_model.classify(image, bbox, shape)
        shape = shape_name(shape)
        if shape == "Flare":
            evidence = water_evidence(image, bbox, shape)
            if evidence and evidence.get("striped"):
                return ColourResult(reason="alternating dark bands on a gate post", structure=True)
        ih, iw = image.shape[:2]
        x0, y0, x1, y1 = [int(round(float(v))) for v in bbox]
        x0, x1 = max(0, x0), min(iw, x1)
        y0, y1 = max(0, y0), min(ih, y1)
        if x1-x0 < 3 or y1-y0 < 8:
            return ColourResult(reason="object crop too small")
        crop = image[y0:y1, x0:x1]
        h, w = crop.shape[:2]
        prior = np.zeros((h, w), np.uint8)
        if shape == "Flare":
            prior[max(0,int(.04*h)):max(1,int(.96*h)),
                  max(0,int(.25*w)):max(1,int(.75*w))] = 255
        elif shape == "Drum":
            cv2.ellipse(prior, (w//2,h//2), (max(1,int(w*.48)),max(1,int(h*.48))),
                        0, 0, 360, 255, -1)
        else:
            prior[:] = 255
        # Estimate nearby water/background from an annulus outside this object.
        pad = max(4, int(.12*max(w,h)))
        xa, ya, xb, yb = max(0,x0-pad), max(0,y0-pad), min(iw,x1+pad), min(ih,y1+pad)
        surrounding = image[ya:yb, xa:xb]
        annulus = np.ones(surrounding.shape[:2], bool)
        annulus[y0-ya:y1-ya,x0-xa:x1-xa] = False
        lab = cv2.cvtColor(crop, cv2.COLOR_BGR2LAB).astype(np.float32)
        if annulus.sum() >= 12:
            bg_lab = cv2.cvtColor(surrounding,cv2.COLOR_BGR2LAB)[annulus]
            background = np.median(bg_lab,axis=0)
        else:
            border = np.zeros((h,w),bool)
            border[[0,-1],:] = True
            border[:,[0,-1]] = True
            background = np.median(lab[border],axis=0)
        foreground = np.linalg.norm(lab-background,axis=2) >= self.config["background_lab_distance"]
        hsv = cv2.cvtColor(crop,cv2.COLOR_BGR2HSV)
        chroma = (hsv[:,:,1]>=self.config["minimum_saturation"]) & (hsv[:,:,2]>=self.config["minimum_value"])
        eligible = (prior>0) & foreground & chroma
        if shape == "Flare" and self.config.get("thin_flare_evidence", False):
            thin = (prior>0) & chroma & self._thin_structure(image, x0, y0, x1, y1)
            if int(thin.sum()) >= self.config["minimum_pixels"]:
                eligible = thin
        support = int(eligible.sum())
        fraction = support/max(1,int((prior>0).sum()))
        if support < self.config["minimum_pixels"] or fraction < self.config["minimum_fraction"]:
            return ColourResult(support_pixels=support,foreground_fraction=fraction,
                                reason="insufficient object colour evidence")
        counts = {}
        for colour, ranges in self.config["hue_ranges"].items():
            hue_mask = np.zeros((h,w),bool)
            for low, high in ranges:
                hue_mask |= (hsv[:,:,0]>=low) & (hsv[:,:,0]<=high)
            counts[colour] = int((hue_mask & eligible).sum())
        fractions = {c:n/support for c,n in counts.items()}
        ordered = sorted(fractions,key=fractions.get,reverse=True)
        first,second = ordered[:2]
        dominance,margin = fractions[first],fractions[first]-fractions[second]
        result = ColourResult(
            evidence_score=float(dominance*max(0.,1.-fractions[second])),
            support_pixels=support,foreground_fraction=float(fraction),fractions=fractions)
        if shape=="Gate" and fractions.get("red",0)>.15 and fractions.get("green",0)>.15:
            result.colour,result.reason = "multicolour","red and green gate markings"
            return result
        if dominance<self.config["minimum_dominance"] or margin<self.config["minimum_margin"]:
            result.reason = "ambiguous colour mixture or boundary hue"
            return result
        allowed = {"Flare":{"red","orange","yellow","blue"},
                   "Drum":{"red","blue"},"Gate":set(fractions)}
        if first not in allowed[shape]:
            result.reason = "colour unsupported for this task object"
            return result
        result.colour,result.reason = first,"object pixel evidence"
        return result


# ---------------------------------------------------------------------------------------------
# Method "water_contrast": colour from the object's deviation from the water beside it.
#
# Under water every channel of an object is attenuated with range and mixed with the veiling
# light of the water (red first), and the camera's exposure / white balance rescale the channels.
# The hue of the raw (or grey-world balanced) pixel is therefore not the paint colour: dark and
# yellow objects read red/orange against a cyan pool. This method works in LINEAR RGB, where the
# water and the camera act per channel (attenuation and gains multiply, the veil adds, a sub-pixel
# rod mixes linearly with the water behind it), and describes the object by its ratio to the
# water/background on the same image rows, just left and right of the box. Gains cancel in the
# ratio; mixing only shrinks it towards 1. A small Gaussian model per shape and colour (fitted on
# labelled views, refit for a real pool with scripts/fit_colour_model.py) turns the evidence into
# a colour or "unknown"; non-object boxes have their own class. docs/PERCEPTION.md.
# ---------------------------------------------------------------------------------------------
_SRGB_LINEAR = None
WATER_FEATURES = ("log(rR/rG)", "log(rB/rG)", "asinh(qG/0.2)", "asinh(qR)", "asinh(qB/0.2)",
                  "log(wR/wG)", "log(wB/wG)", "log(box height/image height)", "log(width/height)")


def srgb_to_linear(image_u8):
    global _SRGB_LINEAR
    if _SRGB_LINEAR is None:
        x = np.arange(256, dtype=np.float32) / 255.
        _SRGB_LINEAR = np.where(x <= .04045, x / 12.92, ((x + .055) / 1.055) ** 2.4).astype(np.float32)
    return _SRGB_LINEAR[image_u8]


def _striped_shaft(ratios):
    """Detect separate dark bands with a painted section between them."""
    profile = cv2.medianBlur(ratios.max(axis=1).astype(np.float32).reshape(-1, 1), 5).ravel()
    runs = np.flatnonzero(np.diff(np.r_[False, profile < .74, False])).reshape(-1, 2)
    length = max(3, int(.025 * len(profile)))
    bands = [(start, end) for start, end in runs if end - start >= length]
    return any(np.count_nonzero(profile[end:start] > 1.20) >= length
               for (_, end), (start, _) in zip(bands, bands[1:]))


def water_evidence(image, bbox, shape):
    """Colour evidence of the object in `bbox` (BGR uint8 frame, raw camera colours) relative to
    the background on the same rows. Returns None (box unusable), {"weak": True} (object not
    separable from the water) or {"weak": False, "x": feature vector, "snr", "n"}."""
    shape = shape_name(shape)
    ih, iw = image.shape[:2]
    x0, y0, x1, y1 = [float(v) for v in bbox]
    bw, bh = x1 - x0, y1 - y0
    if bw < 1 or bh < 6:
        return None
    xi0, xi1 = int(np.floor(max(0., x0))), int(np.ceil(min(iw, x1)))
    lo, hi = (.12, .85) if shape == "Flare" else (.15, .85)     # flare: rod only (no ball / tee / base)
    yi0, yi1 = int(max(0, np.floor(y0 + lo * bh))), int(min(ih, np.ceil(y0 + hi * bh)))
    if yi1 - yi0 < 3 or xi1 - xi0 < 1:
        return None
    margin = int(max(3, round(.6 * bw))) if shape == "Flare" else int(max(3, round(.25 * bw)))
    la, lb = max(0, xi0 - 1 - margin), max(0, xi0 - 1)
    ra, rb = min(iw, xi1 + 1), min(iw, xi1 + 1 + margin)
    if (lb - la) + (rb - ra) < 3:
        return None
    one_side = shape == "Flare" and min(lb - la, rb - ra) < max(2, margin // 2)
    lin = srgb_to_linear(image[yi0:yi1, la:rb])[:, :, ::-1]                    # RGB ROI
    left, right = lin[:, :lb - la], lin[:, ra - la:]
    if one_side:
        bands = right if right.shape[1] >= left.shape[1] else left
    else:
        bands = np.concatenate([left, right], axis=1)
    if bands.shape[1] < 3:
        return None
    background = np.median(bands, axis=1)
    noise = np.median(np.abs(bands - background[:, None]), axis=1) * 1.4826 + 4e-4
    inside = lin[:, xi0 - la:xi1 - la]
    score = np.sqrt((((inside - background[:, None]) / (3. * noise[:, None])) ** 2).sum(axis=2))
    rows = np.arange(inside.shape[0])
    striped = pale_shaft = False
    if shape == "Flare":
        best = np.argmax(score, axis=1)
        top = score[rows, best]
        sel = top > 1.
        if sel.sum() < 3:
            return {"weak": True}
        shaft = inside[rows, best]
        shaft_ratios = (shaft + 1e-3) / (background + 1e-3)
        pix, bg = shaft[sel], background[sel]
        snr = float(np.median(top[sel]))
        striped = _striped_shaft(shaft_ratios)
        red_ratio, green_ratio, blue_ratio = shaft_ratios[sel].T
        blue = ((blue_ratio > 1.08) & (blue_ratio > 1.12 * red_ratio) & (blue_ratio > 1.12 * green_ratio)
                & (red_ratio < 1.20) & (green_ratio < 1.20))
        pale_shaft = bool(np.mean(np.all(shaft_ratios[sel] > 1.20, axis=1)) >= .40 and np.mean(blue) < .30)
        # Rows whose strongest pixel is darker than the water in all three channels: black paint.
        # Task flares are painted in one colour (<= 7 % such rows in the development views); the
        # gate posts have black bands and, seen up close, are sometimes boxed as a "Flare".
        black_rows = float(np.mean(np.all((pix + 1e-3) / (bg + 1e-3) < .6, axis=1)))
        # Width: contiguous columns around the strongest one whose median score over the rod rows
        # stays clearly above the noise. Separates the 15 cm orange obstacle flare (narrow orange
        # core in a translucent sleeve) from the 1.6 cm task rods, which look alike in colour under
        # water; at a few pixels of height it is unreliable, hence the size feature.
        column = np.median(score, axis=0)
        k = int(np.argmax(column))
        threshold = max(.1 * column[k], 1.5)          # noise-referenced: keeps a translucent sleeve
        a = b = k
        # One column below the threshold is bridged: the orange flare's sleeve shows a darker
        # seam at some angles, which cut its width to a rod's in the development views.
        while True:
            if a > 0 and column[a - 1] >= threshold:
                a -= 1
            elif a > 1 and column[a - 2] >= threshold:
                a -= 2
            else:
                break
        while True:
            if b < len(column) - 1 and column[b + 1] >= threshold:
                b += 1
            elif b < len(column) - 2 and column[b + 2] >= threshold:
                b += 2
            else:
                break
        thickness = (b - a + 1) / bh
        if one_side and not striped:
            # A padded YOLO box can touch the edge while the shaft is fully in
            # view. Classify it from the visible side only when the shaft itself
            # has a clear margin.
            min_x, max_x = np.percentile(xi0 + best[sel], (10, 90))
            clearance = max(4., (b - a + 1) / 2 + 1.)
            if min(min_x, iw - 1 - max_x) < clearance:
                return {"weak": True, "reason": "flare at the image edge"}
    else:
        h, w = inside.shape[:2]
        yy, xx = np.mgrid[0:h, 0:w]
        ellipse = ((xx + .5 - w / 2) / (w / 2 + 1e-6)) ** 2 + ((yy + .5 - h / 2) / (h / 2 + 1e-6)) ** 2 <= .8
        mask = ellipse & (score > 2.)
        if mask.sum() < 6:
            return {"weak": True}
        pix = inside[mask]
        bg = np.broadcast_to(background[:, None], inside.shape)[mask]
        snr = float(np.median(score[mask]))
        thickness = 1.
        black_rows = 0.
    rho = (pix + 1e-3) / (bg + 1e-3)
    med_lr, med_q = np.median(np.log(rho), axis=0), np.median(rho - 1., axis=0)
    water = np.median(background, axis=0) + 1e-3                      # the local water / background
    x = [med_lr[0] - med_lr[1], med_lr[2] - med_lr[1], math.asinh(med_q[1] / .2), math.asinh(med_q[0]),
         math.asinh(med_q[2] / .2), math.log(water[0] / water[1]), math.log(water[2] / water[1]),
         math.log(max(bh, 1.) / ih)]
    if shape == "Flare":
        x.append(math.log(max(thickness, 1e-3)))
    return {"weak": False, "x": [float(v) for v in x], "snr": snr, "n": int(len(pix)),
            "black_rows": black_rows, "striped": striped, "pale_shaft": pale_shaft, "one_side": one_side}


class WaterColourModel:
    """Gaussian class models per shape over water_evidence() features, with a reject option.

    model JSON: {"shapes": {"Flare": {"classes": {name: {"mean", "inv_cov", "log_det"}}}, ...},
                 "decision": {"min_posterior", "min_snr", "max_mahalanobis2"}}"""
    NON_COLOURS = ("background",)

    def __init__(self, model):
        if isinstance(model, (str, Path)):
            model = json.loads(Path(model).read_text())
        self.model = model
        self.decision = dict({"min_posterior": .95, "min_snr": 2., "max_mahalanobis2": None,
                              "min_flare_height_fraction": .12, "max_black_rows": .25}, **model.get("decision", {}))
        self.classes = {}
        for shape, spec in model["shapes"].items():
            self.classes[shape] = {name: (np.asarray(c["mean"], float), np.asarray(c["inv_cov"], float), float(c["log_det"]))
                                   for name, c in spec["classes"].items()}

    def posteriors(self, x, shape):
        x = np.asarray(x, float)
        names, logp, m2 = [], [], {}
        for name, (mean, inv_cov, log_det) in self.classes[shape].items():
            d = x - mean
            m2[name] = float(d @ inv_cov @ d)
            names.append(name)
            logp.append(-.5 * (m2[name] + log_det))
        logp = np.asarray(logp)
        p = np.exp(logp - logp.max())
        p /= p.sum()
        return dict(zip(names, (float(v) for v in p))), m2

    def classify(self, image, bbox, shape):
        shape = shape_name(shape)
        if shape not in self.classes:
            return ColourResult(reason="no colour model for " + shape)
        ev = water_evidence(image, bbox, shape)
        if ev is None:
            return ColourResult(reason="object crop too small")
        if ev["weak"]:
            return ColourResult(reason=ev.get("reason", "object not separable from the water"))
        if ev["striped"]:
            return ColourResult(reason="alternating black bands on a gate post", structure=True)
        posterior, m2 = self.posteriors(ev["x"], shape)
        best = max(posterior, key=posterior.get)
        result = ColourResult(evidence_score=posterior[best], support_pixels=ev["n"], foreground_fraction=0.,
                              fractions=posterior)
        d = self.decision
        height = float(bbox[3]) - float(bbox[1])
        small_flare = shape == "Flare" and height < d["min_flare_height_fraction"] * image.shape[0]
        width_fraction = math.exp(ev["x"][-1]) if small_flare else 0.
        orange_min = d.get("min_orange_height_fraction")
        # The simulator's orange obstacle flare has a wide sleeve. It can remain
        # distinguishable after thin task rods have become subpixel.
        resolved_sleeve = (small_flare and orange_min is not None and best == "orange"
                           and not ev["one_side"] and not ev["pale_shaft"]
                           and height >= orange_min * image.shape[0]
                           and posterior[best] >= .985 and ev["snr"] >= 4.
                           and .075 <= width_fraction <= .14 and width_fraction * height >= 2.9)
        if best == "blue" and ev["pale_shaft"]:
            result.reason = "pale support with isolated blue markings"
            result.structure = True
        elif small_flare and not resolved_sleeve:
            # A far flare is a few pixels wide and red is gone: an orange flare at 12 m and a
            # yellow one at 7 m look alike. Decide when closer (the map keeps the generic flare).
            result.reason = "flare too small for a reliable colour"
        elif ev["snr"] < d["min_snr"]:
            result.reason = "weak colour contrast against the water"
        elif shape == "Flare" and ev.get("black_rows", 0.) > d["max_black_rows"]:
            result.reason = "black bands: a striped structure (gate post), not a task flare"
        elif best in self.NON_COLOURS:
            result.reason = "looks like background, not a painted object"
        elif posterior[best] < (max(.98, d["min_posterior"]) if ev["one_side"] else d["min_posterior"]):
            result.reason = "ambiguous between colours"
        elif ev["one_side"] and best == "orange" and math.exp(ev["x"][-1]) < .055:
            result.reason = "orange sleeve width is uncertain near the image edge"
        elif d.get("max_mahalanobis2") is not None and m2[best] > d["max_mahalanobis2"]:
            result.reason = "unlike any trained colour"
        else:
            allowed = {"Flare": {"red", "orange", "yellow", "blue"}, "Drum": {"red", "blue"}, "Gate": set()}
            if best not in allowed.get(shape, set()):
                result.reason = "colour unsupported for this task object"
            else:
                result.colour = best
                result.reason = "resolved orange sleeve" if resolved_sleeve else "water-relative colour model"
        return result


def default_water_model_path():
    return Path(__file__).resolve().parent / "config" / "colour_model.json"


def gray_world(image, limits=(0.6, 3.0), stride=4):
    """Grey-world white balance of a BGR uint8 frame; returns (balanced frame, gains).
    Gains come from mid-tone pixels (no clipped or near-black pixels) of a subsampled
    frame and are limited to `limits`."""
    sample = image[::stride, ::stride].reshape(-1, 3).astype(np.float32)
    usable = (sample.min(axis=1) > 4) & (sample.max(axis=1) < 250)
    if usable.sum() < 50:
        return image, np.ones(3, np.float32)
    means = sample[usable].mean(axis=0) + 1e-3
    gains = np.clip(means.mean() / means, float(limits[0]), float(limits[1])).astype(np.float32)
    lut = np.clip(np.arange(256, dtype=np.float32)[None, :] * gains[:, None] + .5, 0, 255).astype(np.uint8)
    balanced = np.dstack([cv2.LUT(image[:, :, c], lut[c]) for c in range(3)])
    return balanced, gains


def _lab_distance(a, b):
    return np.sqrt(((a-b)**2).sum(axis=-1))


def box_iou(a,b):
    xa,ya,xb,yb = max(a[0],b[0]),max(a[1],b[1]),min(a[2],b[2]),min(a[3],b[3])
    intersection = max(0.,xb-xa)*max(0.,yb-ya)
    area_a,area_b = max(0.,a[2]-a[0])*max(0.,a[3]-a[1]),max(0.,b[2]-b[0])*max(0.,b[3]-b[1])
    return intersection/max(area_a+area_b-intersection,1e-8)


class TemporalColours:
    """Confirm colour on distinct frames of the same camera and object."""

    SOFT_REJECTIONS = {
        "ambiguous between colours",
        "flare too small for a reliable colour",
        "weak colour contrast against the water",
    }

    def __init__(self, stable_frames=2, max_age=.8, bridge_uncertain=False):
        self.stable_frames,self.max_age = int(stable_frames),float(max_age)
        self.bridge_uncertain = bridge_uncertain
        self.tracks,self.next_id,self.last_stamp = {},1,None

    def _can_bridge(self, track, box, result, stamp):
        # Keep evidence through one soft rejection when the same object still
        # overlaps and the raw colour model still favours the prior candidate.
        support = result.fractions.get(track["candidate"], 0.)
        # A narrow moving shaft can lose overlap quickly. Accept less overlap
        # when the model strongly favours the same colour despite its size or contrast.
        overlap = .25 if support >= .90 else .35
        return (self.bridge_uncertain and track["count"] > 0 and not result.structure
                and result.reason in self.SOFT_REJECTIONS
                and stamp - track["evidence_stamp"] <= self.max_age
                and (not track["bridged"] or stamp == track["stamp"])
                and box_iou(box, track["box"]) >= overlap and support > .5)

    def update(self, shapes, boxes, results, stamp):
        if self.last_stamp is not None and stamp<self.last_stamp:
            self.tracks.clear()
        self.last_stamp = stamp
        self.tracks = {i:t for i,t in self.tracks.items() if 0<=stamp-t["stamp"]<=self.max_age}
        pairs = []
        for oi,(shape,box) in enumerate(zip(shapes,boxes)):
            for ti,track in self.tracks.items():
                if shape!=track["shape"]:
                    continue
                iou = box_iou(box,track["box"])
                center = np.array([(box[0]+box[2])/2,(box[1]+box[3])/2])
                old = track["box"]
                previous = np.array([(old[0]+old[2])/2,(old[1]+old[3])/2])
                distance = np.linalg.norm(center-previous)/max(12.,box[3]-box[1])
                if iou>.15 or distance<.18:
                    pairs.append((1-iou+distance,oi,ti))
        assignments,used_tracks = {},set()
        for _,oi,ti in sorted(pairs):
            if oi not in assignments and ti not in used_tracks:
                assignments[oi] = ti
                used_tracks.add(ti)
        output = []
        for oi,(shape,box,result) in enumerate(zip(shapes,boxes,results)):
            ti = assignments.get(oi)
            if ti is None:
                ti,self.next_id = self.next_id,self.next_id+1
                track = {"candidate": "unknown", "count": 0, "evidence_stamp": -math.inf, "bridged": False}
            else:
                track = self.tracks[ti]
            recent = ""
            if result.colour == "unknown":
                if self._can_bridge(track, box, result, stamp):
                    track["bridged"] = True
                    if track["count"] >= self.stable_frames:
                        recent = track["candidate"]
                else:
                    track.update(candidate="unknown", count=0, evidence_stamp=-math.inf, bridged=False)
            elif stamp > track["evidence_stamp"]:
                same = (result.colour == track["candidate"]
                        and stamp - track["evidence_stamp"] <= self.max_age)
                track.update(candidate=result.colour, count=track["count"] + 1 if same else 1,
                             evidence_stamp=stamp, bridged=False)
            track.update(shape=shape,box=list(box),stamp=stamp)
            self.tracks[ti] = track
            out = copy.deepcopy(result)
            out.track_id = ti
            out.stable = (result.colour != "unknown" and result.colour == track["candidate"]
                          and track["count"] >= self.stable_frames)
            out.recent_colour = recent
            if not out.stable:
                out.colour = "unknown"
                if result.colour!="unknown":
                    out.reason = "waiting for consistent frames"
            output.append(out)
        return output
