import cv2
import numpy as np
import tensorrt as trt
import pycuda.driver as cuda
import pycuda.autoinit

# COCO class IDs we treat as a valid "target" (kept in sync with webcam_yolo_node.py /
# gazebo_yolo_node.py, which use the same convention): 0 = person, 67 = cell phone.
TARGET_CLASSES = (0, 67)


class TensorRTYOLOv8:
    def __init__(self, engine_path, K_matrix, known_object_width=0.5,
                 conf_thres=0.4, iou_thres=0.45, target_classes=TARGET_CLASSES):
        """
        Loads TensorRT Engine for YOLOv8 and initializes camera intrinsics.
        K_matrix: 3x3 camera intrinsic matrix
        known_object_width: Real world width of the target in meters (for monocular 3D estimation)
        """
        self.logger = trt.Logger(trt.Logger.WARNING)
        self.engine = self._load_engine(engine_path)
        self.context = self.engine.create_execution_context()

        self.K = np.array(K_matrix, dtype=np.float32)
        self.fx = self.K[0, 0]
        self.fy = self.K[1, 1]
        self.cx = self.K[0, 2]
        self.cy = self.K[1, 2]

        self.known_object_width = known_object_width
        self.conf_thres = conf_thres
        self.iou_thres = iou_thres
        self.target_classes = target_classes

        # Allocate memory buffers for TensorRT
        self.inputs, self.outputs, self.bindings, self.stream = self._allocate_buffers(self.engine)

    def _load_engine(self, engine_path):
        with open(engine_path, "rb") as f, trt.Runtime(self.logger) as runtime:
            return runtime.deserialize_cuda_engine(f.read())

    def _allocate_buffers(self, engine):
        inputs = []
        outputs = []
        bindings = []
        stream = cuda.Stream()

        for i in range(engine.num_io_tensors):
            tensor_name = engine.get_tensor_name(i)
            size = trt.volume(engine.get_tensor_shape(tensor_name))
            dtype = trt.nptype(engine.get_tensor_dtype(tensor_name))

            # Allocate host and device buffers
            host_mem = cuda.pagelocked_empty(size, dtype)
            device_mem = cuda.mem_alloc(host_mem.nbytes)

            bindings.append(int(device_mem))

            if engine.get_tensor_mode(tensor_name) == trt.TensorIOMode.INPUT:
                inputs.append({'host': host_mem, 'device': device_mem, 'name': tensor_name})
            else:
                outputs.append({'host': host_mem, 'device': device_mem, 'name': tensor_name})

        return inputs, outputs, bindings, stream

    def preprocess(self, img):
        """
        Resize, normalize, and transpose (HWC -> CHW) the OpenCV Mat image.
        """
        input_shape = self.engine.get_tensor_shape(self.inputs[0]['name'])
        input_h, input_w = input_shape[2], input_shape[3]

        img_resized = cv2.resize(img, (input_w, input_h))
        img_rgb = cv2.cvtColor(img_resized, cv2.COLOR_BGR2RGB)

        img_normalized = img_rgb.astype(np.float32) / 255.0
        img_chw = np.transpose(img_normalized, (2, 0, 1))

        return np.expand_dims(img_chw, axis=0).ravel()

    def postprocess(self, output_data, orig_shape):
        """
        Decodes the raw YOLOv8 TensorRT output into the best-matching target bbox.

        Assumes the standard ultralytics `model.export(format="engine")` layout:
        output tensor shape (1, 4 + num_classes, num_anchors) — box regression
        [cx, cy, w, h] in *model input* pixel space, followed by per-class confidence
        scores (already sigmoid-activated; YOLOv8 has no separate objectness score).
        If your engine was exported differently (e.g. with NMS baked in via
        `end2end=True`), this decode step will need to be adjusted accordingly.

        Returns [x1, y1, x2, y2] in the *original* frame's pixel coordinates for the
        highest-confidence detection among `self.target_classes`, or None if nothing
        matched.
        """
        out_shape = self.engine.get_tensor_shape(self.outputs[0]['name'])  # e.g. (1, 84, 8400)
        num_channels = int(out_shape[1])
        num_anchors = int(out_shape[2])

        preds = np.array(output_data, dtype=np.float32).reshape(num_channels, num_anchors).T  # (N, 4+nc)

        boxes_cxcywh = preds[:, :4]
        class_scores = preds[:, 4:]

        class_ids = np.argmax(class_scores, axis=1)
        confidences = class_scores[np.arange(len(class_ids)), class_ids]

        mask = (confidences >= self.conf_thres) & np.isin(class_ids, self.target_classes)
        if not np.any(mask):
            return None

        boxes_cxcywh = boxes_cxcywh[mask]
        confidences = confidences[mask]

        # cx,cy,w,h -> x,y,w,h (top-left origin) for cv2.dnn.NMSBoxes
        x = boxes_cxcywh[:, 0] - boxes_cxcywh[:, 2] / 2.0
        y = boxes_cxcywh[:, 1] - boxes_cxcywh[:, 3] / 2.0
        w = boxes_cxcywh[:, 2]
        h = boxes_cxcywh[:, 3]
        nms_boxes = np.stack([x, y, w, h], axis=1)

        indices = cv2.dnn.NMSBoxes(nms_boxes.tolist(), confidences.tolist(), self.conf_thres, self.iou_thres)
        if indices is None or len(indices) == 0:
            return None
        indices = np.array(indices).flatten()

        # Keep the highest-confidence surviving detection
        best_idx = indices[np.argmax(confidences[indices])]
        bx, by, bw, bh = nms_boxes[best_idx]

        # Scale from model input space back to the original frame size
        input_shape = self.engine.get_tensor_shape(self.inputs[0]['name'])
        input_h, input_w = int(input_shape[2]), int(input_shape[3])
        orig_h, orig_w = orig_shape[:2]
        scale_x = orig_w / float(input_w)
        scale_y = orig_h / float(input_h)

        x1 = float(bx * scale_x)
        y1 = float(by * scale_y)
        x2 = float((bx + bw) * scale_x)
        y2 = float((by + bh) * scale_y)

        return [x1, y1, x2, y2]

    def estimate_3d_position(self, bbox):
        """
        Estimate 3D position using the pinhole camera model.
        Since we have a monocular camera, we use the known real-world width of the target.
        """
        x1, y1, x2, y2 = bbox

        # Bounding box center and width in pixels
        bbox_w_px = x2 - x1
        u_c = (x1 + x2) / 2.0
        v_c = (y1 + y2) / 2.0

        # Distance (Z) estimation using focal length and known real-world width
        # Z = (f_x * Real_Width) / Pixel_Width
        if bbox_w_px == 0:
            return np.array([0, 0, 0])

        Z = (self.fx * self.known_object_width) / bbox_w_px

        # X and Y coordinate estimation in camera frame
        X = (u_c - self.cx) * Z / self.fx
        Y = (v_c - self.cy) * Z / self.fy

        return np.array([X, Y, Z])

    def infer(self, img):
        """
        Run inference on the image and return the 3D position of the target.
        Returns (None, None) if no target-class detection survives confidence/NMS filtering.
        """
        # Preprocess
        preprocessed = self.preprocess(img)
        np.copyto(self.inputs[0]['host'], preprocessed)

        # Transfer input data to device asynchronously
        for inp in self.inputs:
            cuda.memcpy_htod_async(inp['device'], inp['host'], self.stream)

        # Run inference
        self.context.execute_async_v2(bindings=self.bindings, stream_handle=self.stream.handle)

        # Transfer predictions back to host asynchronously
        for out in self.outputs:
            cuda.memcpy_dtoh_async(out['host'], out['device'], self.stream)

        # Synchronize the stream
        self.stream.synchronize()

        # Parse output
        bbox = self.postprocess(self.outputs[0]['host'], img.shape)
        if bbox is None:
            return None, None

        # Estimate 3D coords
        pos_3d = self.estimate_3d_position(bbox)

        return pos_3d, bbox


if __name__ == "__main__":
    # Example Camera Matrix
    K = [[800, 0, 320],
         [0, 800, 240],
         [0, 0, 1]]

    print("TensorRTYOLOv8 wrapper is ready for deployment.")
    # Initialize Wrapper (Assuming an engine exists)
    # trt_yolo = TensorRTYOLOv8("yolov8n.engine", K_matrix=K, known_object_width=0.5)

    # fake_img = np.zeros((480, 640, 3), dtype=np.uint8)
    # pos_3d, bbox = trt_yolo.infer(fake_img)
    # if pos_3d is not None:
    #     print(f"Target 3D Position: {pos_3d}")
    # else:
    #     print("No target detected in frame.")
