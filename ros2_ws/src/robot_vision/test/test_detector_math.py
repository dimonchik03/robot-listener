"""YOLOX decoding and class mapping without the ONNX model."""
import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from robot_vision import yolox
from robot_vision.classes import category_evidence, category_weights

SIZE = 64   # 8x8 + 4x4 + 2x2 anchors


def raw_with(anchor, label, obj=0.9, cls=0.8, wh=(0.0, 0.0), xy=(0.0, 0.0)):
    n = sum((SIZE // s) ** 2 for s in yolox.STRIDES)
    raw = np.zeros((n, 85), dtype=np.float32)
    raw[anchor, 0:2] = xy
    raw[anchor, 2:4] = wh
    raw[anchor, 4] = obj
    raw[anchor, 5 + yolox.COCO_CLASSES.index(label)] = cls
    return raw


def test_decode_places_a_box_on_its_grid_cell():
    # Anchor 9 of the stride-8 level is cell (x=1, y=1): centre (8, 8) px,
    # exp(0) * 8 = 8 px wide.
    decoded = yolox.decode(raw_with(9, 'chair'), SIZE)
    assert decoded[9, :4].tolist() == [8.0, 8.0, 8.0, 8.0]


def test_postprocess_scales_back_to_the_image_and_scores_obj_times_cls():
    out = yolox.postprocess(yolox.decode(raw_with(9, 'chair'), SIZE), 0.5, (128, 128, 3))
    assert len(out) == 1
    label, score, box = out[0]
    assert label == 'chair' and math.isclose(score, 0.72, rel_tol=1e-5)
    assert np.allclose(box, (8.0, 8.0, 24.0, 24.0))


def test_class_filter_and_threshold():
    decoded = yolox.decode(raw_with(9, 'person'), SIZE)
    assert yolox.postprocess(decoded, 1.0, (64, 64, 3), classes={'chair'}) == []
    weak = yolox.decode(raw_with(9, 'chair', obj=0.3, cls=0.3), SIZE)
    assert yolox.postprocess(weak, 1.0, (64, 64, 3), score_threshold=0.15) == []


def test_a_wanted_class_survives_when_another_class_is_stronger():
    raw = raw_with(9, 'bench', obj=0.9, cls=0.7)
    raw[9, 5 + yolox.COCO_CLASSES.index('dining table')] = 0.3
    decoded = yolox.decode(raw, SIZE)
    out = yolox.postprocess(decoded, 1.0, (64, 64, 3), score_threshold=0.15,
                            classes={'dining table', 'chair'})
    assert [d[0] for d in out] == ['dining table']
    assert math.isclose(out[0][1], 0.27, rel_tol=1e-5)
    # Without a vocabulary the argmax wins, as in the upstream demo.
    plain = yolox.postprocess(decoded, 1.0, (64, 64, 3), score_threshold=0.15)
    assert [d[0] for d in plain] == ['bench']


def test_nms_keeps_the_stronger_of_two_overlapping_boxes():
    boxes = np.array([[0, 0, 10, 10], [1, 1, 11, 11], [30, 30, 40, 40]], dtype=float)
    keep = yolox.nms(boxes, np.array([0.5, 0.9, 0.4]), 0.45)
    assert keep == [1, 2]


def test_letterbox_keeps_aspect_and_pads_with_114():
    img = np.zeros((270, 480, 3), dtype=np.uint8)
    blob, ratio = yolox.letterbox(img, 640)
    assert blob.shape == (1, 3, 640, 640) and math.isclose(ratio, 640 / 480)
    # 270 x 480 scaled by 4/3 fills rows 0-359; the rest is padding.
    assert blob[0, 0, 300, 10] == 0.0 and blob[0, 0, 600, 10] == 114.0


def test_table_couch_chair_mapping():
    assert category_weights('dining table') == [('table', 1.0)]
    assert category_weights('bench') == []
    # Without a measured size an armchair query must accept chair-like boxes.
    assert dict(category_weights('chair'))['armchair'] == 0.5
    assert category_weights('chair', 0.45) == [('chair', 1.0)]
    assert category_weights('chair', 0.72) == [('armchair', 1.0)]
    assert category_weights('couch', 1.8) == [('sofa', 1.0)]
    assert category_weights('couch', 0.75) == [('armchair', 1.0)]


def test_category_evidence_sums_labels():
    ev = category_evidence({'chair': 0.7, 'couch': 0.4}, extent=0.72)
    assert math.isclose(ev['armchair'], 1.1)
    assert 'chair' not in ev and 'sofa' not in ev
