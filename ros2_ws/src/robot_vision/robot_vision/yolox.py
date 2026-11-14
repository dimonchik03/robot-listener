"""YOLOX object detector on ONNX Runtime (CPU), pre/post-processing in numpy.

YOLOX: Ge, Liu, Wang, Li, Sun, "YOLOX: Exceeding YOLO Series in 2021",
arXiv:2107.08430. The ONNX files are the official COCO exports (release
0.1.1rc0, see config/vision-assets.yaml). That export takes a BGR 0..255 image
letterboxed into a square with value 114 and leaves the box regression raw
(decode_in_inference=False), so the grid/stride decode below is part of the
model contract, as in the upstream ONNX demo.

The detector knows nothing about ROS or about our object vocabulary; classes.py
maps COCO labels onto it.
"""

import numpy as np

COCO_CLASSES = (
    'person', 'bicycle', 'car', 'motorcycle', 'airplane', 'bus', 'train', 'truck',
    'boat', 'traffic light', 'fire hydrant', 'stop sign', 'parking meter', 'bench',
    'bird', 'cat', 'dog', 'horse', 'sheep', 'cow', 'elephant', 'bear', 'zebra',
    'giraffe', 'backpack', 'umbrella', 'handbag', 'tie', 'suitcase', 'frisbee',
    'skis', 'snowboard', 'sports ball', 'kite', 'baseball bat', 'baseball glove',
    'skateboard', 'surfboard', 'tennis racket', 'bottle', 'wine glass', 'cup',
    'fork', 'knife', 'spoon', 'bowl', 'banana', 'apple', 'sandwich', 'orange',
    'broccoli', 'carrot', 'hot dog', 'pizza', 'donut', 'cake', 'chair', 'couch',
    'potted plant', 'bed', 'dining table', 'toilet', 'tv', 'laptop', 'mouse',
    'remote', 'keyboard', 'cell phone', 'microwave', 'oven', 'toaster', 'sink',
    'refrigerator', 'book', 'clock', 'vase', 'scissors', 'teddy bear',
    'hair drier', 'toothbrush')

STRIDES = (8, 16, 32)
PAD_VALUE = 114
DEFAULT_SCORE = 0.25
DEFAULT_NMS_IOU = 0.45


def letterbox(image_bgr, size):
    """Resize keeping the aspect ratio into a size x size canvas, top-left."""
    import cv2
    h, w = image_bgr.shape[:2]
    ratio = min(size / h, size / w)
    nh, nw = int(round(h * ratio)), int(round(w * ratio))
    canvas = np.full((size, size, 3), PAD_VALUE, dtype=np.uint8)
    canvas[:nh, :nw] = cv2.resize(image_bgr, (nw, nh), interpolation=cv2.INTER_LINEAR)
    blob = canvas.transpose(2, 0, 1)[None].astype(np.float32)
    return np.ascontiguousarray(blob), ratio


def grids(size, strides=STRIDES):
    cells, scale = [], []
    for s in strides:
        n = size // s
        xv, yv = np.meshgrid(np.arange(n), np.arange(n))
        g = np.stack((xv, yv), 2).reshape(-1, 2)
        cells.append(g)
        scale.append(np.full((g.shape[0], 1), s))
    return np.concatenate(cells).astype(np.float32), np.concatenate(scale).astype(np.float32)


def decode(raw, size):
    """(N, 85) raw head output -> boxes cx, cy, w, h in input pixels + scores."""
    cells, scale = grids(size)
    out = np.array(raw, dtype=np.float32, copy=True)
    out[:, :2] = (out[:, :2] + cells) * scale
    out[:, 2:4] = np.exp(out[:, 2:4]) * scale
    return out


def iou(box, boxes):
    x1 = np.maximum(box[0], boxes[:, 0])
    y1 = np.maximum(box[1], boxes[:, 1])
    x2 = np.minimum(box[2], boxes[:, 2])
    y2 = np.minimum(box[3], boxes[:, 3])
    inter = np.clip(x2 - x1, 0, None) * np.clip(y2 - y1, 0, None)
    area = (box[2] - box[0]) * (box[3] - box[1])
    areas = (boxes[:, 2] - boxes[:, 0]) * (boxes[:, 3] - boxes[:, 1])
    return inter / np.maximum(area + areas - inter, 1e-9)


def nms(boxes, scores, threshold):
    order = np.argsort(-scores)
    keep = []
    while order.size:
        i = order[0]
        keep.append(int(i))
        if order.size == 1:
            break
        rest = order[1:]
        order = rest[iou(boxes[i], boxes[rest]) <= threshold]
    return keep


def postprocess(decoded, ratio, image_shape, score_threshold=DEFAULT_SCORE,
                nms_iou=DEFAULT_NMS_IOU, classes=None):
    """Decoded head output -> [(label, score, (x1, y1, x2, y2))] in image pixels.

    Without `classes`: each anchor keeps its best class, class-aware NMS, as in
    the upstream demo (multiclass_nms). With `classes` (the task vocabulary),
    every wanted class is thresholded on its OWN score: a distant table whose
    anchor says "bench" 0.63 and "dining table" 0.24 still yields the table,
    instead of vanishing with the bench (measured on the Fuel table at 3 m).
    """
    obj = decoded[:, 4:5]
    scores = obj * decoded[:, 5:]
    cx, cy, w, h = (decoded[:, k] for k in range(4))
    boxes = np.stack((cx - w / 2, cy - h / 2, cx + w / 2, cy + h / 2), 1) / ratio
    hgt, wid = image_shape[:2]
    boxes[:, [0, 2]] = boxes[:, [0, 2]].clip(0, wid - 1)
    boxes[:, [1, 3]] = boxes[:, [1, 3]].clip(0, hgt - 1)
    if classes is None:
        label_idx = scores.argmax(1)
        best = scores[np.arange(len(scores)), label_idx]
        candidates = [(label, np.flatnonzero((best >= score_threshold) & (label_idx == label)),
                       best) for label in np.unique(label_idx)]
    else:
        candidates = []
        for name in classes:
            label = COCO_CLASSES.index(name)
            column = scores[:, label]
            candidates.append((label, np.flatnonzero(column >= score_threshold), column))
    out = []
    for label, sel, column in candidates:
        if sel.size == 0:
            continue
        for k in nms(boxes[sel], column[sel], nms_iou):
            j = sel[k]
            out.append((COCO_CLASSES[label], float(column[j]),
                        tuple(float(v) for v in boxes[j])))
    out.sort(key=lambda d: -d[1])
    return out


class Detector:
    """Thin ONNX Runtime wrapper; `detect(bgr)` -> postprocess() output."""

    def __init__(self, model_path, input_size, threads=2, score_threshold=DEFAULT_SCORE,
                 nms_iou=DEFAULT_NMS_IOU, classes=None):
        import onnxruntime as ort
        options = ort.SessionOptions()
        # The machine runs Gazebo, Nav2 and SLAM as well; two threads keep the
        # detector from starving them (measured cost in docs/test-cases.md).
        options.intra_op_num_threads = threads
        options.inter_op_num_threads = 1
        self.session = ort.InferenceSession(model_path, sess_options=options,
                                            providers=['CPUExecutionProvider'])
        self.input_name = self.session.get_inputs()[0].name
        self.size = int(input_size)
        self.score_threshold = score_threshold
        self.nms_iou = nms_iou
        self.classes = set(classes) if classes else None

    def detect(self, image_bgr):
        blob, ratio = letterbox(image_bgr, self.size)
        raw = self.session.run(None, {self.input_name: blob})[0][0]
        return postprocess(decode(raw, self.size), ratio, image_bgr.shape,
                           self.score_threshold, self.nms_iou, self.classes)
