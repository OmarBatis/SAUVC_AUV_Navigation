"""Compatibility with the original AUV task nodes' string class IDs."""
from .colour import navigation_label, shape_name


def task_label(record):
    """Compose task identity from shape and OpenCV pixels only.

    Generic shapes remain visible when colour is unknown. In particular,
    an uncertain flare is never silently labelled as a coloured task target.
    """
    shape = shape_name(record["shape"])
    colour = record.get("colour", {}).get("colour", "unknown")
    return navigation_label(shape, colour) or shape.lower()


def box_geometry(box):
    x0, y0, x1, y1 = (float(value) for value in box)
    return (x0 + x1) / 2, (y0 + y1) / 2, max(0., x1 - x0), max(0., y1 - y0)
