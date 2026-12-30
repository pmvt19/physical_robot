from collections import defaultdict

import cv2
import numpy as np
import torch
import torchvision

from physical_robot.models.object_detection.utils.faster_rcnn_classes import CLASSES


class FasterRCNN:
    def __init__(self, use_gpu: bool = True, confidence_threshold: float = 0.9):
        self.model = torchvision.models.detection.fasterrcnn_resnet50_fpn(
            pretrained=True
        )
        self.model.eval()

        self.device: str = "cpu"

        if use_gpu:
            if torch.cuda.is_available():
                self.device = "cuda"
            elif torch.backends.mps.is_available():
                self.device = "mps"

        self.model = self.model.to(self.device)

        print(f"FasterRCNN is using device: {self.device}")

        self.confidence_threshold = confidence_threshold

    def preprocess_frame(
        self, frame: np.ndarray, do_transpose: bool = True
    ) -> np.ndarray:
        preprocessed_frame = frame.copy()
        preprocessed_frame = np.flip(preprocessed_frame, axis=1)
        if do_transpose:
            preprocessed_frame = preprocessed_frame.transpose((2, 0, 1))
        preprocessed_frame = preprocessed_frame / 255.0
        return preprocessed_frame

    def _batch_single_image(self, image: np.ndarray) -> np.ndarray:
        return image[np.newaxis, :]

    def inference(self, image: np.ndarray) -> dict:
        preprocessed_frame = self.preprocess_frame(image)
        batch_image = self._batch_single_image(preprocessed_frame)
        batch_image = torch.FloatTensor(batch_image).to(self.device)
        with torch.no_grad():
            result = self.model(batch_image)[0]
        return result

    def process_detections(
        self, detections: dict, supress_nonhuman: bool = True
    ) -> dict:
        num_objects_detected = detections["labels"].size()[0]
        scores = detections["scores"]
        processed_detections = defaultdict(list)

        for i in range(num_objects_detected):
            score = scores[i]
            if score > self.confidence_threshold:
                idx = int(detections["labels"][i])
                box = detections["boxes"][i].cpu().detach().numpy().astype(int)

                # Skip all non person detections if flag is set
                if supress_nonhuman and idx != 1:
                    continue

                processed_detections["labels"].append(idx)
                processed_detections["boxes"].append(box)
                processed_detections["scores"].append(score)

        return processed_detections

    def draw_detections(
        self, canvas_frame: np.ndarray, processed_detections: dict
    ) -> None:
        num_detections = len(processed_detections["labels"])
        for d_idx in range(num_detections):
            idx = processed_detections["labels"][d_idx]
            start_x, start_y, end_x, end_y = processed_detections["boxes"][d_idx]

            cv2.rectangle(
                img=canvas_frame,
                pt1=(start_x, start_y),
                pt2=(end_x, end_y),
                color=(255, 0, 0),
                thickness=2
            )
            cv2.putText(
                img=canvas_frame,
                text=str(CLASSES[idx]),
                org=(start_x, start_y - 10),
                fontFace=cv2.FONT_HERSHEY_SIMPLEX,
                fontScale=0.5,
                color=(255, 0, 0),
                thickness=2,
            )

    def process_and_draw_detections(
        self, canvas_frame: np.ndarray, detections: list
    ) -> None:
        processed_detections = self.process_detections(
            detections, supress_nonhuman=False
        )
        self.draw_detections(canvas_frame, processed_detections)


if __name__ == "__main__":
    detector = FasterRCNN()

    cap = cv2.VideoCapture(1)  # Use 1 if on Mac and have an iPhone?

    ret, frame = cap.read()

    while ret:
        ret, frame = cap.read()

        cv2.imshow("frame", frame)
        if cv2.waitKey(1) == ord("q"):
            break

        frame_copy = frame.copy()

        detections = detector.inference(frame)
        detector.process_and_draw_detections(frame_copy, detections)

        cv2.imshow("frame copy", frame_copy)
