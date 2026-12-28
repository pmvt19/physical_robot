import torch
import torchvision
from torchvision.models.detection.faster_rcnn import FastRCNNPredictor
import cv2 
import numpy as np 
import time 
# from pytorch_classes import CLASSES

CLASSES = {0: u'__background__',
1 : u'person',
2 : u'bicycle',
3 : u'car',
4 : u'motorcycle',
5 : u'airplane',
6 : u'bus',
7 : u'train',
8 : u'truck',
9 : u'boat',
10 : u'traffic light',
11 : u'fire hydrant',
12 : u'street sign',
13 : u'stop sign',
14 : u'parking meter',
15 : u'bench',
16 : u'bird',
17 : u'cat',
18 : u'dog',
19 : u'horse',
20 : u'sheep',
21 : u'cow',
22 : u'elephant',
23 : u'bear',
24 : u'zebra',
25 : u'giraffe',
26 : u'hat',
27 : u'backpack',
28 : u'umbrella',
29 : u'shoe',
30 : u'eye glasses',
31 : u'handbag',
32 : u'tie',
33 : u'suitcase',
34 : u'frisbee',
35 : u'skis',
36 : u'snowboard',
37 : u'sports ball',
38 : u'kite',
39 : u'baseball bat',
40 : u'baseball glove',
41 : u'skateboard',
42 : u'surfboard',
43 : u'tennis racket',
44 : u'bottle',
45 : u'plate',
46 : u'wine glass',
47 : u'cup',
48 : u'fork',
49 : u'knife',
50 : u'spoon',
51 : u'bowl',
52 : u'banana',
53 : u'apple',
54 : u'sandwich',
55 : u'orange',
56 : u'broccoli',
57 : u'carrot',
58 : u'hot dog',
59 : u'pizza',
60 : u'donut',
61 : u'cake',
62 : u'chair',
63 : u'couch',
64 : u'potted plant',
65 : u'bed',
66 : u'mirror',
67 : u'dining table',
68 : u'window',
69 : u'desk',
70 : u'toilet',
71 : u'door',
72 : u'tv',
73 : u'laptop',
74 : u'mouse',
75 : u'remote',
76 : u'keyboard',
77 : u'cell phone',
78 : u'microwave',
79 : u'oven',
80 : u'toaster',
81 : u'sink',
82 : u'refrigerator',
83 : u'blender',
84 : u'book',
85 : u'clock',
86 : u'vase',
87 : u'scissors',
88 : u'teddy bear',
89 : u'hair drier',
90 : u'toothbrush',
91 : u'hair brush'}

class FasterRCNN:
    def __init__(self, use_gpu: bool = True):
        self.model = torchvision.models.detection.fasterrcnn_resnet50_fpn(pretrained=True)
        self.model.eval()

        self.device: str = "cpu" 

        if use_gpu:
            if torch.cuda.is_available():
                self.device = "cuda"
            elif torch.backends.mps.is_available():
                self.device = "mps"

        self.model = self.model.to(self.device)

    def _batch_single_image(self, image: np.ndarray) -> np.ndarray:
        return image[np.newaxis, :]

    def inference(self, image: np.ndarray):
        image = image.transpose((2, 0, 1))
        batch_image = self._batch_single_image(image)
        batch_image = torch.FloatTensor(batch_image).to(self.device)
        with torch.no_grad():
            result = self.model(batch_image)
        return result


if __name__ == "__main__":
    detector = FasterRCNN()
    
    cap = cv2.VideoCapture(1) # Use 1 if on Mac and have an iPhone?

    ret, frame = cap.read()

    while ret:
        ret, frame = cap.read()

        cv2.imshow("frame", frame)
        if cv2.waitKey(1) == ord('q'):
            break

        frame_copy = frame.copy()

        # Extract the Dimensions of the frame
        width = int(cap.get(3))
        height = int(cap.get(4))

        frame = cv2.resize(frame, (640, 360))
        frame = np.flip(frame, axis=1)
        

        # frame = frame.transpose((2, 0, 1))
        frame = frame / 255.0
        # frame = np.expand_dims(frame, axis=0)

        # frame = frame.double()

        # print("Frame Size:", frame.shape)

        # frame = torch.from_numpy(frame.copy())
        # frame = frame.double()
        # frame = torch.FloatTensor(frame)
        # print("Frame Size After Conversion:", type(frame))
        frame_copy = np.flip(frame_copy, axis=1)
        detections = detector.inference(frame)

        detections = detections[0]

        num_objects_detected = detections['labels'].size()[0]

        boxes = detections['boxes']
        labels = detections['labels']
        scores = detections['scores']

        frame_copy = cv2.resize(frame_copy, (640, 360))

        for i in range(num_objects_detected):
            if scores[i] > 0.9:
                
                idx = int(detections["labels"][i])
                start_x, start_y, end_x, end_y = detections['boxes'][i].cpu().detach().numpy().astype(int)
                frame_copy = cv2.rectangle(frame_copy.copy(), (start_x, start_y), (end_x, end_y), (255, 0, 0), 2)
                cv2.putText(frame_copy, str(CLASSES[idx]), (start_x, start_y-10), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 0, 0), 2)

        frame_resize = cv2.resize(frame_copy, (640, 360))
        cv2.imshow("frame copy", frame_copy)
        cv2.imshow("frame resize", frame_resize)

