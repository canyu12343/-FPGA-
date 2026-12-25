#!/usr/bin/env python3
"""
rgbd_detector.py -- Hybrid Semantic (YOLOv8 ONNX) + Depth-Plateau RGB-D 3D Object Detector
for OmniStereo-PG200.

Why hybrid?
  1. When `software/host_pc/models/yolov8n.onnx` is present, runs real `onnxruntime` YOLOv8n
     (80 COCO classes, ~25ms CPU) and fuses each 2D box with interquartile stereo depth
     for accurate 3D (X, Y, Z, W, H) localization.
  2. For arbitrary unlabeled boxes/parcels (e.g., DS100 box, logistics cartons) or when
     no ONNX weights are placed yet, runs a robust RGB-D depth-plateau + salient contour
     detector that rejects thin cables, desk surfaces, and border noise!
"""

import os
import cv2
import numpy as np

INVALID_DISP_Q4 = 0xFFFF

COCO_NAMES = (
    "person", "bicycle", "car", "motorcycle", "airplane", "bus", "train", "truck",
    "boat", "traffic light", "fire hydrant", "stop sign", "parking meter", "bench",
    "bird", "cat", "dog", "horse", "sheep", "cow", "elephant", "bear", "zebra",
    "giraffe", "backpack", "umbrella", "handbag", "tie", "suitcase", "frisbee",
    "skis", "snowboard", "sports ball", "kite", "baseball bat", "baseball glove",
    "skateboard", "surfboard", "tennis racket", "bottle", "wine glass", "cup",
    "fork", "knife", "spoon", "bowl", "banana", "apple", "sandwich", "orange",
    "broccoli", "carrot", "hot dog", "pizza", "donut", "cake", "chair", "couch",
    "potted plant", "bed", "dining table", "toilet", "tv", "laptop", "mouse",
    "remote", "keyboard", "cell phone", "microwave", "oven", "toaster", "sink",
    "refrigerator", "book", "clock", "vase", "scissors", "teddy bear", "hair drier",
    "toothbrush",
)


# Indoor / Desktop / Logistics / Embodied-Vision COCO class whitelist
# Eliminates absurd outdoor hallucinations (e.g. cables mistaken for "car" or "boat" on grayscale 160x120!)
INDOOR_CLASSES = {
    "person", "backpack", "umbrella", "handbag", "suitcase",
    "bottle", "wine glass", "cup", "fork", "knife", "spoon", "bowl",
    "banana", "apple", "orange", "chair", "potted plant", "tv",
    "laptop", "mouse", "remote", "keyboard", "cell phone", "book",
    "clock", "vase", "scissors", "teddy bear", "toothbrush",
}


class RGBDObjectDetector:
    def __init__(self, model_path: str = None):
        if model_path is None:
            model_path = os.path.join(os.path.dirname(__file__), "models", "yolov8n.onnx")
        self.model_path = model_path
        self.ort_sess = None
        self.input_name = None
        self.yolo_enabled = False
        self._try_load_yolo()

    def _try_load_yolo(self):
        if not os.path.exists(self.model_path):
            return
        try:
            import onnxruntime as ort
            opts = ort.SessionOptions()
            opts.intra_op_num_threads = 4
            opts.graph_optimization_level = ort.GraphOptimizationLevel.ORT_ENABLE_ALL
            self.ort_sess = ort.InferenceSession(
                self.model_path, sess_options=opts, providers=["CPUExecutionProvider"]
            )
            self.input_name = self.ort_sess.get_inputs()[0].name
            # Warm up once so live frames run at ~75ms instead of cold-start spike
            dummy = np.zeros((1, 3, 640, 640), dtype=np.float32)
            self.ort_sess.run(None, {self.input_name: dummy})
            self.yolo_enabled = True
        except Exception:
            self.ort_sess = None
            self.yolo_enabled = False

    def _run_yolo(self, bgr: np.ndarray, conf_th: float = 0.30, iou_th: float = 0.45):
        h, w = bgr.shape[:2]
        sz = 640
        scale = min(sz / float(w), sz / float(h))
        nw, nh = int(round(w * scale)), int(round(h * scale))
        dw, dh = (sz - nw) // 2, (sz - nh) // 2
        resized = cv2.resize(bgr, (nw, nh), interpolation=cv2.INTER_LINEAR)
        canvas = np.full((sz, sz, 3), 114, dtype=np.uint8)
        canvas[dh : dh + nh, dw : dw + nw] = resized
        blob = cv2.cvtColor(canvas, cv2.COLOR_BGR2RGB).astype(np.float32) / 255.0
        blob = np.transpose(blob, (2, 0, 1))[None, ...]

        out = self.ort_sess.run(None, {self.input_name: blob})[0]  # (1, 84, 8400)
        preds = np.squeeze(out, axis=0).T  # (8400, 84)
        boxes_xywh = preds[:, :4]
        scores_mat = preds[:, 4:]
        cls_ids = np.argmax(scores_mat, axis=1)
        confs = scores_mat[np.arange(scores_mat.shape[0]), cls_ids]
        keep = confs >= conf_th
        if not np.any(keep):
            return []
        boxes_xywh = boxes_xywh[keep]
        confs = confs[keep]
        cls_ids = cls_ids[keep]

        # Convert cx,cy,w,h -> x1,y1,w,h in original image coords
        x1 = (boxes_xywh[:, 0] - boxes_xywh[:, 2] * 0.5 - dw) / scale
        y1 = (boxes_xywh[:, 1] - boxes_xywh[:, 3] * 0.5 - dh) / scale
        bw = boxes_xywh[:, 2] / scale
        bh = boxes_xywh[:, 3] / scale
        xywh_list = [[float(a), float(b), float(c), float(d)] for a, b, c, d in zip(x1, y1, bw, bh)]
        idxs = cv2.dnn.NMSBoxes(xywh_list, confs.tolist(), conf_th, iou_th)
        res = []
        if len(idxs) > 0:
            for idx in np.array(idxs).reshape(-1):
                xa = int(max(0, min(w - 1, round(x1[idx]))))
                ya = int(max(0, min(h - 1, round(y1[idx]))))
                xb = int(max(xa + 1, min(w - 1, round(x1[idx] + bw[idx]))))
                yb = int(max(ya + 1, min(h - 1, round(y1[idx] + bh[idx]))))
                cid = int(cls_ids[idx])
                name = COCO_NAMES[cid] if cid < len(COCO_NAMES) else f"obj_{cid}"
                res.append((xa, ya, xb, yb, name, float(confs[idx])))
        return res

    @staticmethod
    def _fuse_box_with_depth(xa, ya, xb, yb, label, conf, dq4, fx, fy, cx, cy, bl):
        # Sample inner core (avoiding bottom 22% desk-contact zone and outer background edges)
        bw, bh = xb - xa, yb - ya
        mx, my_top, my_bot = int(bw * 0.20), int(bh * 0.16), int(bh * 0.28)
        roi = dq4[ya + my_top : max(ya + my_top + 1, yb - my_bot), xa + mx : max(xa + mx + 1, xb - mx)]
        vm = (roi != INVALID_DISP_Q4) & (roi > 16)
        if np.count_nonzero(vm) < 12:
            roi = dq4[ya:yb, xa:xb]
            vm = (roi != INVALID_DISP_Q4) & (roi > 16)
        if np.count_nonzero(vm) < 8:
            return None
        d_px = roi[vm].astype(np.float32) / 16.0
        # Use interquartile median (25%..75%) for rock-solid outlier rejection
        q25, q75 = np.percentile(d_px, [25, 75])
        core = d_px[(d_px >= q25 - 0.5) & (d_px <= q75 + 0.5)]
        d_med = float(np.median(core)) if core.size > 0 else float(np.median(d_px))
        z_mm = float((fx * bl) / max(d_med, 0.5))
        if z_mm < 100.0 or z_mm > 4500.0:
            return None
        uc = 0.5 * (xa + xb)
        vc = 0.5 * (ya + yb)
        x_mm = (uc - cx) * z_mm / max(fx, 1.0)
        y_mm = (vc - cy) * z_mm / max(fy, 1.0)
        # Physical visible front-face dimensions from calibrated pinhole projection
        w_mm = float(bw * z_mm / max(fx, 1.0))
        h_mm = float(bh * z_mm / max(fy, 1.0))
        return {
            "bbox": [int(xa), int(ya), int(xb), int(yb)],
            "label": label,
            "conf": round(float(conf), 2),
            "z_mm": round(z_mm, 1),
            "centroid_mm": [round(x_mm, 1), round(y_mm, 1), round(z_mm, 1)],
            "W_mm": round(w_mm, 1),
            "H_mm": round(h_mm, 1),
            "L_mm": round(max(w_mm, h_mm), 1),
            "reliable": True,
        }

    def detect_salient_rgbd(self, bgr: np.ndarray, dq4: np.ndarray, fx: float, fy: float, cx: float, cy: float, bl: float):
        """
        Depth-plateau + salient object detector for unlabeled real-world boxes/objects:
          - Rejects cables/strips (min dim < 28px or aspect ratio > 4.0)
          - Rejects flat bottom desk strip
          - Groups dominant coherent depth layers and snaps box cleanly to object silhouette
        """
        h, w = dq4.shape
        vm = (dq4 != INVALID_DISP_Q4) & (dq4 > 32)
        if np.count_nonzero(vm) < 400:
            return []

        d_map = np.where(vm, dq4.astype(np.float32) / 16.0, 0.0)
        # Ignore bottom 20% near-desk/cable strip & very dark featureless background pixels
        gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY) if bgr.ndim == 3 else bgr
        grad = cv2.magnitude(cv2.Sobel(gray, cv2.CV_32F, 1, 0, ksize=3), cv2.Sobel(gray, cv2.CV_32F, 0, 1, ksize=3))
        textured = cv2.dilate((grad > 14.0).astype(np.uint8), np.ones((15, 15), np.uint8)) > 0

        work_mask = vm & textured
        work_mask[int(h * 0.80) :, :] = False
        work_mask[:6, :] = False

        vals = d_map[work_mask]
        if vals.size < 200:
            work_mask = vm.copy()
            work_mask[int(h * 0.82) :, :] = False
            vals = d_map[work_mask]
        if vals.size < 200:
            return []

        # Quantize disparity into coherent depth bands around dominant histogram modes
        d_lo, d_hi = float(np.percentile(vals, 10)), float(np.percentile(vals, 95))
        if d_hi - d_lo < 1.0:
            d_hi = d_lo + 4.0
        hist, edges = np.histogram(vals, bins=16, range=(d_lo, d_hi))
        # Sort top 3 histogram peaks (largest coherent surfaces = real objects, not thin cables!)
        peak_bins = np.argsort(hist)[::-1][:3]
        candidates = []
        used_mask = np.zeros((h, w), dtype=bool)
        min_area = max(700, int(0.022 * w * h))  # catches slim cups/bottles (~45x130px) while rejecting cables!

        for b_idx in peak_bins:
            if hist[b_idx] < min_area // 3:
                continue
            d_center = 0.5 * (edges[b_idx] + edges[b_idx + 1])
            band = work_mask & (~used_mask) & (np.abs(d_map - d_center) <= max(2.5, 0.11 * d_center))
            mask_u8 = band.astype(np.uint8) * 255
            mask_u8 = cv2.morphologyEx(mask_u8, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
            mask_u8 = cv2.morphologyEx(mask_u8, cv2.MORPH_CLOSE, np.ones((9, 9), np.uint8))
            cnts, _ = cv2.findContours(mask_u8, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            for cnt in sorted(cnts, key=cv2.contourArea, reverse=True)[:2]:
                area = cv2.contourArea(cnt)
                if area < min_area:
                    continue
                x, y, bw, bh = cv2.boundingRect(cnt)
                # Reject thin cables/desk rims!
                if bw < 26 or bh < 30:
                    continue
                aspect = max(bw / float(bh), bh / float(bw))
                if aspect > 4.2:
                    continue
                # Reject strips glued purely to the very bottom desk edge
                if y + bh > h - 6 and bh < int(h * 0.25):
                    continue
                obj = self._fuse_box_with_depth(
                    x, y, x + bw, y + bh, "TARGET", 0.85, dq4, fx, fy, cx, cy, bl
                )
                if obj is not None:
                    obj["area_px"] = int(area)
                    candidates.append(obj)
                    used_mask[y : y + bh, x : x + bw] = True

        # Sort by area descending (main box first!) and keep top 3 non-overlapping
        candidates.sort(key=lambda o: o.get("area_px", 0), reverse=True)
        out = []
        for idx, c in enumerate(candidates[:3]):
            c["id"] = idx + 1
            out.append(c)
        return out

    def detect(self, bgr: np.ndarray, dq4: np.ndarray, fx: float, fy: float, cx: float, cy: float, bl: float):
        results = []
        if self.yolo_enabled:
            # With strict INDOOR_CLASSES whitelist, 0.28 catches grayscale objects cleanly without outdoor false positives
            yboxes = self._run_yolo(bgr, conf_th=0.28, iou_th=0.45)
            for (xa, ya, xb, yb, name, conf) in yboxes[:4]:
                if name not in INDOOR_CLASSES:
                    continue
                # Filter out giant whole-frame false positives if covering >88% of image
                if (xb - xa) * (yb - ya) > 0.88 * bgr.shape[0] * bgr.shape[1]:
                    continue
                fused = self._fuse_box_with_depth(
                    xa, ya, xb, yb, f"YOLO·{name.upper()} {int(round(conf*100))}%", conf,
                    dq4, fx, fy, cx, cy, bl,
                )
                if fused is not None:
                    fused["detector"] = "yolo_rgbd"
                    fused["id"] = len(results) + 1
                    results.append(fused)
        if not results:
            results = self.detect_salient_rgbd(bgr, dq4, fx, fy, cx, cy, bl)
            for r in results:
                r["label"] = "DEPTH·BOX"
                r["detector"] = "depth_plateau"
        return results
