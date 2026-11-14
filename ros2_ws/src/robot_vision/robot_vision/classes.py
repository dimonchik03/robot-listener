"""COCO detector labels -> the object vocabulary of the robot.

The vocabulary is robot_speech.intents.OBJECT_CLASSES: table, chair, sofa,
armchair. COCO has 'dining table', 'chair' and 'couch' but no armchair; an
armchair comes out of the detector as 'chair' or 'couch' (measured on the Fuel
armchair: 'chair' 0.76). Metric size separates them, and only depth gives it:
the long side of the observed footprint is ~0.5 m for a dining chair, ~0.7 m
for an armchair and ~1.8 m for a sofa. Without a reliable extent (RGB + lidar,
where the scan plane cuts four thin legs) an armchair query has to accept
every chair-like object - that is part of what the A3 comparison measures.

'bench' is deliberately NOT mapped: on the Fuel furniture the detector calls a
distant table or an armchair a bench, and mapping it would turn every such
confusion into a confident wrong category. Its score is simply not evidence.
"""

CATEGORIES = ('table', 'chair', 'sofa', 'armchair')
DETECTOR_LABELS = ('dining table', 'chair', 'couch')

# Long side of the footprint (m) that separates the chair-like categories.
CHAIR_MAX_M = 0.60
SOFA_MIN_M = 1.20
# A category with no extent information still gets this share of the evidence,
# so it remains findable, ranked below the unambiguous one.
AMBIGUOUS_WEIGHT = 0.5


def category_weights(label, extent=None):
    """[(category, weight)] a detection with this COCO label supports.

    extent: long side of the object's footprint in metres, or None when it is
    not measured reliably.
    """
    if label == 'dining table':
        return [('table', 1.0)]
    if label not in ('chair', 'couch'):
        return []
    if extent is None:
        if label == 'chair':
            return [('chair', 1.0), ('armchair', AMBIGUOUS_WEIGHT)]
        return [('sofa', 1.0), ('armchair', AMBIGUOUS_WEIGHT)]
    if extent >= SOFA_MIN_M:
        return [('sofa', 1.0)] if label == 'couch' else [('sofa', AMBIGUOUS_WEIGHT)]
    if extent > CHAIR_MAX_M:
        return [('armchair', 1.0)]
    return [('chair', 1.0)] if label == 'chair' else [('armchair', AMBIGUOUS_WEIGHT)]


def category_evidence(label_scores, extent=None):
    """Sum of label evidence {coco_label: score} -> {category: evidence}."""
    out = {}
    for label, score in label_scores.items():
        for category, weight in category_weights(label, extent):
            out[category] = out.get(category, 0.0) + weight * score
    return out
