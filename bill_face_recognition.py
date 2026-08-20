"""
Face recognition module for Bill Control GUI.
Uses InsightFace (SCRFD + ArcFace) via ONNX Runtime.
Runs on Windows PC, processes frames from Bill's MJPEG camera stream.

Enrollment:
    - Capture a frame, detect faces, store embedding + name to disk
Recognition:
    - Compare detected face embeddings against enrolled faces using cosine similarity
"""

import os
import json
import threading
import time
import numpy as np

# InsightFace / ONNX loaded lazily
_app = None
_app_lock = threading.Lock()

# Directory for enrolled face data
DATA_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "face_data")
ENROLLED_FILE = os.path.join(DATA_DIR, "enrolled_faces.json")

# Recognition threshold (cosine similarity)
SIMILARITY_THRESHOLD = 0.35


def _get_app():
    """Lazy-load InsightFace model (downloads on first use)."""
    global _app
    if _app is not None:
        return _app
    with _app_lock:
        if _app is not None:
            return _app
        from insightface.app import FaceAnalysis
        app = FaceAnalysis(
            name="buffalo_s",  # small model, good for CPU
            providers=["CPUExecutionProvider"],
        )
        app.prepare(ctx_id=-1, det_size=(320, 320))
        _app = app
        return _app


def _cosine_similarity(a, b):
    a = np.array(a, dtype=np.float32)
    b = np.array(b, dtype=np.float32)
    dot = np.dot(a, b)
    norm = np.linalg.norm(a) * np.linalg.norm(b)
    if norm == 0:
        return 0.0
    return float(dot / norm)


def _load_enrolled():
    """Load enrolled faces from disk."""
    if not os.path.exists(ENROLLED_FILE):
        return {}
    with open(ENROLLED_FILE, "r") as f:
        return json.load(f)


def _save_enrolled(data):
    """Save enrolled faces to disk."""
    os.makedirs(DATA_DIR, exist_ok=True)
    with open(ENROLLED_FILE, "w") as f:
        json.dump(data, f, indent=2)


class FaceRecognizer:
    """Thread-safe face recognition engine."""

    def __init__(self):
        self.enrolled = {}  # {name: [embedding_list]}
        self.enabled = False
        self._last_results = []  # [(bbox, name, score)]
        self._lock = threading.Lock()
        self._loading = False
        self._loaded = False
        self._load_error = None
        self._load_enrolled()

    def _load_enrolled(self):
        try:
            data = _load_enrolled()
            self.enrolled = data
        except Exception:
            self.enrolled = {}

    def start_loading(self, callback=None):
        """Start loading the model in a background thread.
        callback(success, error_msg) is called on completion."""
        if self._loaded or self._loading:
            if callback:
                callback(self._loaded, self._load_error)
            return

        self._loading = True

        def do_load():
            try:
                _get_app()
                self._loaded = True
                self._load_error = None
            except Exception as e:
                self._load_error = str(e)
                self._loaded = False
            finally:
                self._loading = False
                if callback:
                    callback(self._loaded, self._load_error)

        threading.Thread(target=do_load, daemon=True).start()

    @property
    def is_ready(self):
        return self._loaded and not self._loading

    @property
    def is_loading(self):
        return self._loading

    def detect_and_recognize(self, frame_rgb):
        """Run face detection + recognition on an RGB numpy frame.

        Returns list of (bbox, name, confidence) tuples.
        bbox is [x1, y1, x2, y2] in pixel coordinates.
        """
        if not self._loaded:
            return []

        try:
            import cv2
            # InsightFace expects BGR
            frame_bgr = cv2.cvtColor(frame_rgb, cv2.COLOR_RGB2BGR)
            app = _get_app()
            faces = app.get(frame_bgr)

            results = []
            for face in faces:
                bbox = face.bbox.astype(int).tolist()
                det_score = float(face.det_score)

                name = "Unknown"
                best_sim = 0.0

                if hasattr(face, "embedding") and face.embedding is not None:
                    embedding = face.embedding.tolist()
                    # Compare against enrolled faces
                    for enrolled_name, enrolled_embeddings in self.enrolled.items():
                        for enrolled_emb in enrolled_embeddings:
                            sim = _cosine_similarity(embedding, enrolled_emb)
                            if sim > best_sim:
                                best_sim = sim
                                if sim >= SIMILARITY_THRESHOLD:
                                    name = enrolled_name

                results.append((bbox, name, best_sim if name != "Unknown" else det_score))

            with self._lock:
                self._last_results = results
            return results

        except Exception:
            return []

    def get_last_results(self):
        with self._lock:
            return list(self._last_results)

    def enroll_face(self, frame_rgb, name):
        """Detect faces in frame and enroll the largest one under the given name.
        Returns (success, message)."""
        if not self._loaded:
            return False, "Model not loaded yet"

        try:
            import cv2
            frame_bgr = cv2.cvtColor(frame_rgb, cv2.COLOR_RGB2BGR)
            app = _get_app()
            faces = app.get(frame_bgr)

            if not faces:
                return False, "No face detected in frame"

            # Pick the largest face (by bbox area)
            largest = max(faces, key=lambda f: (f.bbox[2] - f.bbox[0]) * (f.bbox[3] - f.bbox[1]))

            if not hasattr(largest, "embedding") or largest.embedding is None:
                return False, "Could not extract face embedding"

            embedding = largest.embedding.tolist()

            # Add to enrolled
            if name not in self.enrolled:
                self.enrolled[name] = []
            self.enrolled[name].append(embedding)
            _save_enrolled(self.enrolled)

            count = len(self.enrolled[name])
            return True, f"Enrolled '{name}' ({count} sample{'s' if count > 1 else ''})"

        except Exception as e:
            return False, f"Enrollment error: {e}"

    def enroll_from_file(self, image_path, name):
        """Enroll a face from an image file on disk.
        Returns (success, message)."""
        if not self._loaded:
            return False, "Model not loaded yet"

        try:
            import cv2
            img_bgr = cv2.imread(image_path)
            if img_bgr is None:
                return False, f"Could not read image: {image_path}"

            app = _get_app()
            faces = app.get(img_bgr)

            if not faces:
                return False, "No face detected in image"

            # Pick the largest face
            largest = max(faces, key=lambda f: (f.bbox[2] - f.bbox[0]) * (f.bbox[3] - f.bbox[1]))

            if not hasattr(largest, "embedding") or largest.embedding is None:
                return False, "Could not extract face embedding"

            embedding = largest.embedding.tolist()

            if name not in self.enrolled:
                self.enrolled[name] = []
            self.enrolled[name].append(embedding)
            _save_enrolled(self.enrolled)

            count = len(self.enrolled[name])
            fname = os.path.basename(image_path)
            return True, f"Enrolled '{name}' from {fname} ({count} sample{'s' if count > 1 else ''})"

        except Exception as e:
            return False, f"Enrollment error: {e}"

    def remove_person(self, name):
        """Remove all enrolled data for a person."""
        if name in self.enrolled:
            del self.enrolled[name]
            _save_enrolled(self.enrolled)
            return True
        return False

    def list_enrolled(self):
        """Return list of (name, sample_count) tuples."""
        return [(name, len(embs)) for name, embs in self.enrolled.items()]

    def clear_results(self):
        with self._lock:
            self._last_results = []
