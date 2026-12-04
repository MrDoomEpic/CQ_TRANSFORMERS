"""ONNX Runtime (CPU) inference for the sign/box detector. numpy + OpenCV +
onnxruntime only; no ROS. Used by detector_node and by the tools in vision/.

Model contract (written by vision/carvision_train/export.py):
  input  `images`  float32 [1,3,H,W], RGB, 0..1 (normalisation is in the graph)
  output `boxes`   float32 [N,4]  x0,y0,x1,y1 in input pixels
  output `scores`  float32 [N,C]
  metadata: `names` (JSON list of class names), `input_size` ("WxH")
The frame is stretched to WxH (no letterbox): pick a model aspect close to the
camera's.
"""
import json

import cv2
import numpy as np


def nms(boxes, scores, iou_thr):
    """Greedy NMS. boxes [N,4] xyxy, scores [N] -> kept indices (by score)."""
    order = np.argsort(-scores)
    x0, y0, x1, y1 = boxes[:, 0], boxes[:, 1], boxes[:, 2], boxes[:, 3]
    area = (x1 - x0) * (y1 - y0)
    keep = []
    while order.size:
        i = order[0]
        keep.append(int(i))
        if order.size == 1:
            break
        rest = order[1:]
        iw = np.minimum(x1[i], x1[rest]) - np.maximum(x0[i], x0[rest])
        ih = np.minimum(y1[i], y1[rest]) - np.maximum(y0[i], y0[rest])
        inter = np.clip(iw, 0, None) * np.clip(ih, 0, None)
        iou = inter / np.maximum(area[i] + area[rest] - inter, 1e-9)
        order = rest[iou <= iou_thr]
    return keep


class OnnxDetector:
    def __init__(self, model_path, threads=2, score_thr=0.4, iou_thr=0.5, max_det=20, pre_nms=200, spin=False):
        import onnxruntime as ort
        so = ort.SessionOptions()
        so.intra_op_num_threads = int(threads)
        so.inter_op_num_threads = 1
        so.execution_mode = ort.ExecutionMode.ORT_SEQUENTIAL
        so.graph_optimization_level = ort.GraphOptimizationLevel.ORT_ENABLE_ALL
        # by default do not let idle worker threads spin: the other nodes need
        # the cores. spin=True trades CPU for a somewhat lower latency.
        so.add_session_config_entry('session.intra_op.allow_spinning', '1' if spin else '0')
        self.sess = ort.InferenceSession(model_path, sess_options=so, providers=['CPUExecutionProvider'])
        meta = self.sess.get_modelmeta().custom_metadata_map
        inp = self.sess.get_inputs()[0]
        self.input_name = inp.name
        if 'input_size' in meta:
            self.w, self.h = (int(v) for v in meta['input_size'].split('x'))
        else:
            self.h, self.w = int(inp.shape[2]), int(inp.shape[3])
        self.names = json.loads(meta['names']) if 'names' in meta else None
        self.meta = dict(meta)
        self.score_thr, self.iou_thr, self.max_det, self.pre_nms = score_thr, iou_thr, max_det, pre_nms
        if self.names is None:
            nc = self.sess.get_outputs()[1].shape[1]
            self.names = [f'class{i}' for i in range(nc)]

    def infer(self, bgr):
        """-> list of (x0, y0, x1, y1, score, class_index), pixels of `bgr`,
        best first."""
        h0, w0 = bgr.shape[:2]
        blob = cv2.dnn.blobFromImage(bgr, 1 / 255.0, (self.w, self.h), swapRB=True)
        boxes, scores = self.sess.run(None, {self.input_name: blob})
        cls = scores.argmax(axis=1)
        sc = scores[np.arange(len(cls)), cls]
        sel = np.nonzero(sc >= self.score_thr)[0]
        if sel.size == 0:
            return []
        if sel.size > self.pre_nms:
            sel = sel[np.argsort(-sc[sel])[:self.pre_nms]]
        b, s, c = boxes[sel], sc[sel], cls[sel]
        # class-wise NMS in one pass: shift each class to its own region
        off = c[:, None].astype(np.float32) * (max(self.w, self.h) + 1.0)
        keep = nms(b + off, s, self.iou_thr)[:self.max_det]
        sx, sy = w0 / self.w, h0 / self.h
        return [(float(b[i, 0] * sx), float(b[i, 1] * sy), float(b[i, 2] * sx), float(b[i, 3] * sy),
                 float(s[i]), int(c[i])) for i in keep]
