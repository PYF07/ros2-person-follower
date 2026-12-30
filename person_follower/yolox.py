"""Small wrapper that finds people with a YOLOX model through OpenCV."""

import cv2
import numpy as np

INPUT_SIZE = 416
STRIDES = (8, 16, 32)
PERSON = 0  # class index in the COCO data set


class PersonDetector:
    """Run YOLOX on an image and return the boxes of all people."""

    def __init__(self, model_path, score_threshold=0.4, nms_threshold=0.45):
        self.net = cv2.dnn.readNetFromONNX(model_path)
        self.score_threshold = score_threshold
        self.nms_threshold = nms_threshold
        self.grid, self.stride = self.make_grid()

    @staticmethod
    def make_grid():
        """Return the cell position and stride of every YOLOX prediction."""
        cells, strides = [], []
        for stride in STRIDES:
            size = INPUT_SIZE // stride
            y, x = np.mgrid[:size, :size]
            cells.append(np.stack((x, y), axis=-1).reshape(-1, 2))
            strides.append(np.full((size * size, 1), stride))
        return np.concatenate(cells), np.concatenate(strides)

    @staticmethod
    def letterbox(image):
        """Resize to the network input and pad the rest with grey."""
        height, width = image.shape[:2]
        ratio = INPUT_SIZE / max(height, width)
        new_width, new_height = int(width * ratio), int(height * ratio)
        padded = np.full((INPUT_SIZE, INPUT_SIZE, 3), 114, dtype=np.uint8)
        padded[:new_height, :new_width] = cv2.resize(image, (new_width, new_height))
        return padded, ratio

    def detect(self, image):
        """Return a list of (score, x, y, width, height); x and y are the box centre."""
        padded, ratio = self.letterbox(image)
        self.net.setInput(padded.transpose(2, 0, 1)[None].astype(np.float32))
        output = self.net.forward()[0]

        scores = output[:, 4] * output[:, 5 + PERSON]
        keep = scores > self.score_threshold
        if not keep.any():
            return []
        scores = scores[keep]
        centres = (output[keep, :2] + self.grid[keep]) * self.stride[keep] / ratio
        sizes = np.exp(output[keep, 2:4]) * self.stride[keep] / ratio

        corners = np.hstack((centres - sizes / 2, sizes))
        chosen = cv2.dnn.NMSBoxes(
            corners.tolist(), scores.tolist(), self.score_threshold, self.nms_threshold)
        return [(float(scores[i]), *map(float, centres[i]), *map(float, sizes[i]))
                for i in np.array(chosen).flatten()]
