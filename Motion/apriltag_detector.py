"""
apriltag_detector.py — AprilTag home marker detection

Wraps the pupil-apriltags library for real hardware detection.
Falls back gracefully to demo mode if the library is not installed.

Installation on Pi:
    pip install pupil-apriltags opencv-python-headless

Usage:
    detector = AprilTagDetector()
    result   = detector.detect(frame)   # frame is a numpy BGR array
    # result: {'x_centroid': int, 'confidence': float, 'tag_id': int} or None
"""

from config import IMAGE_WIDTH_PX, DEMO_MODE

_apriltag_available = False

try:
    from pupil_apriltags import Detector as _PupilDetector
    import cv2
    _apriltag_available = True
except ImportError:
    pass


class AprilTagDetector:
    """
    Detects AprilTag markers (family: tag36h11) in camera frames.

    In DEMO mode or if pupil-apriltags is not installed:
    Returns None (detection is handled by vision_interface.py demo layer).
    """

    # Camera intrinsics for Pi Camera Module 3 (IMX708) at 640×480
    # These are approximate — calibrate for best results
    _FX = 600.0
    _FY = 600.0
    _CX = IMAGE_WIDTH_PX / 2
    _CY = 240.0

    # Tag physical size in meters (measure your printed tag)
    TAG_SIZE_M = 0.15

    # Confidence is derived from decision_margin — scale to [0, 1]
    _MARGIN_SCALE = 100.0

    def __init__(self, tag_family="tag36h11", target_tag_id=0):
        """
        Args:
            tag_family (str): AprilTag family — must match your printed tags
            target_tag_id (int): ID of the home base tag (default 0)
        """
        self.target_tag_id = target_tag_id
        self._detector     = None

        if DEMO_MODE or not _apriltag_available:
            if not DEMO_MODE and not _apriltag_available:
                print("[APRILTAG] pupil-apriltags not installed — AprilTag detection disabled.")
            return

        self._detector = _PupilDetector(
            families=tag_family,
            nthreads=2,
            quad_decimate=2.0,      # Speed up detection — reduce for accuracy
            decode_sharpening=0.25
        )
        print(f"[APRILTAG] Detector ready — family={tag_family}, target_id={target_tag_id}")

    def detect(self, frame):
        """
        Run AprilTag detection on a single camera frame.

        Args:
            frame (np.ndarray): BGR image from camera

        Returns:
            dict with x_centroid, confidence, tag_id — or None if not found
        """
        if self._detector is None:
            return None

        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)

        detections = self._detector.detect(
            gray,
            estimate_tag_pose=False,    # Pose not needed for 1D steering
            camera_params=[self._FX, self._FY, self._CX, self._CY],
            tag_size=self.TAG_SIZE_M
        )

        for det in detections:
            if det.tag_id != self.target_tag_id:
                continue

            cx         = int(det.center[0])
            confidence = round(min(det.decision_margin / self._MARGIN_SCALE, 1.0), 2)

            return {
                "x_centroid": cx,
                "confidence": confidence,
                "tag_id":     det.tag_id,
                "label":      f"APRILTAG_{det.tag_id}"
            }

        return None
