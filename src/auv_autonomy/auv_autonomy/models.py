from dataclasses import dataclass, field
import re
import numpy as np


LABELS = (
    "blue_drum", "blue_flare", "gate", "orange_flare",
    "red_flare", "red_drum", "yellow_flare", "flare", "drum",
)
CLASS_IDS = {name: i for i, name in enumerate(LABELS)}


def canonical_label(value):
    """Remap model labels by name; never assume a checkpoint's numeric order."""
    text = str(value).strip().lower()
    text = re.sub(r"\.(webm|mp4|avi)$", "", text)
    text = re.sub(r"[\s-]+", "_", text).replace("pail", "drum")
    if text.isdigit() and 0 <= int(text) < len(LABELS):
        return LABELS[int(text)]
    if text not in CLASS_IDS:
        raise ValueError("Unknown target class: " + str(value))
    return text


@dataclass(eq=False)          # identity equality: fields hold numpy arrays
class Target:
    label: str
    position: np.ndarray
    covariance: np.ndarray
    stamp: float
    confidence: float = 1.0
    radius: float = 0.1
    height: float = 1.0
    normal: object = None
    method: str = ""
    camera: str = "front"
    track_id: int = 0
    hits: int = 1
    range_from_camera: float = float("nan")

    def __post_init__(self):
        self.label = canonical_label(self.label)
        self.position = np.asarray(self.position, dtype=float).reshape(3)
        self.covariance = np.asarray(self.covariance, dtype=float).reshape(3, 3)
        if not np.isfinite(self.position).all() or not np.isfinite(self.covariance).all():
            raise ValueError("Non-finite target geometry")
        self.covariance = (self.covariance + self.covariance.T) / 2
        if np.linalg.eigvalsh(self.covariance).min() < -1e-8:
            raise ValueError("Invalid target covariance")
        if self.normal is not None:
            n = np.asarray(self.normal, dtype=float).reshape(3)
            if not np.isfinite(n).all() or np.linalg.norm(n) < 1e-6:
                raise ValueError("Invalid gate normal")
            self.normal = n / np.linalg.norm(n)


@dataclass(eq=False)          # identity equality: fields hold numpy arrays
class Obstacle:
    position: np.ndarray
    radius: float
    track_id: int = 0
    label: str = ""


@dataclass(eq=False)          # identity equality: fields hold numpy arrays
class Decision:
    velocity: np.ndarray = field(default_factory=lambda: np.zeros(2))
    yaw_rate: float = 0.0
    depth: float = 0.6
    state: str = "IDLE"
    target_id: int = 0
    contact_allowed: bool = False
    event: str = ""
