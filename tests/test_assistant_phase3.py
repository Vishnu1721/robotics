"""Phase 3: detection, positions, prerecorded images, camera source (mocked), reactions."""

import cv2
import numpy as np
import pytest

pytest.importorskip("mujoco")

from assistant.brain.agent import Brain
from assistant.log import EventLog
from assistant.robot import RobotController
from assistant.vision import sources
from assistant.vision.detect import (
    FACE_MODEL,
    Detection,
    Detector,
    detect_colored_objects,
)
from assistant.vision.make_samples import SAMPLE_PHOTO, generate
from assistant.vision.reactions import ReactionEngine

needs_face = pytest.mark.skipif(
    not (FACE_MODEL.exists() and SAMPLE_PHOTO.exists()), reason="run scripts/fetch_vision_models.sh"
)


def blank():
    return np.full((480, 640, 3), 140, np.uint8)


# ------------------------------------------------------------------ colours
@pytest.mark.parametrize(
    ("bgr", "label"),
    [
        ((30, 30, 220), "red_object"),
        ((200, 80, 20), "blue_object"),
        ((40, 200, 40), "green_object"),
        ((20, 210, 230), "yellow_object"),
    ],
)
def test_color_objects_and_positions(bgr, label):
    img = blank()
    cv2.rectangle(img, (40, 200), (120, 300), bgr, -1)  # left third
    dets = detect_colored_objects(img)
    assert [d.label for d in dets] == [label]
    d = dets[0]
    assert d.region == "left"
    assert d.center == pytest.approx(((40 + 81 / 2) / 640, (200 + 101 / 2) / 480), abs=0.01)
    assert d.area == pytest.approx(81 * 101 / (640 * 480), rel=0.05)


def test_regions_and_ignored_noise():
    img = blank()
    cv2.circle(img, (320, 240), 40, (30, 30, 220), -1)  # centre, solid
    cv2.rectangle(img, (500, 50), (620, 200), (30, 30, 220), 2)  # thin outline → ignored
    cv2.circle(img, (600, 450), 3, (30, 30, 220), -1)  # speck → ignored
    dets = detect_colored_objects(img)
    assert len(dets) == 1 and dets[0].region == "center"
    assert detect_colored_objects(blank()) == []


def test_detector_rejects_bad_frames():
    with pytest.raises(ValueError):
        Detector(face_model=None).detect(np.zeros((10, 10), np.uint8))


def test_detector_without_face_model():
    d = Detector(face_model=None)
    assert d.available == {"person(face)": False, "colored_objects": True}


@needs_face
def test_face_detection_on_real_photo():
    dets = [d for d in Detector().detect(cv2.imread(str(SAMPLE_PHOTO))) if d.label == "person"]
    assert len(dets) >= 8  # crowded selfie (11 faces found by YuNet in testing)
    assert all(0 <= d.center[0] <= 1 and d.confidence >= 0.7 for d in dets)


# ------------------------------------------------------- prerecorded images
@needs_face
def test_generated_sequence(tmp_path):
    paths = generate(tmp_path)
    det = Detector()
    labels = {p.name: sorted(d.label for d in det.detect(cv2.imread(str(p)))) for p in paths}
    assert labels == {
        "01_empty.png": [],
        "02_person_left.png": ["person"],
        "03_person_and_red_ball.png": ["person", "red_object"],
        "04_blue_cup_right.png": ["blue_object"],
        "05_empty.png": [],
    }


def test_image_frames(tmp_path):
    cv2.imwrite(str(tmp_path / "b.png"), blank())
    cv2.imwrite(str(tmp_path / "a.png"), blank())
    (tmp_path / "notes.txt").write_text("x")
    assert [n for n, _ in sources.image_frames([tmp_path])] == ["a.png", "b.png"]
    with pytest.raises(FileNotFoundError):
        list(sources.image_frames([]))


def test_camera_source_mocked(monkeypatch):
    class FakeCap:
        def __init__(self, idx):
            self.n = 0

        def isOpened(self):
            return True

        def set(self, *a):
            pass

        def read(self):
            self.n += 1
            return (self.n <= 2), blank()

        def release(self):
            pass

    monkeypatch.setattr(sources.cv2, "VideoCapture", FakeCap)
    frames = list(sources.camera_frames(0, max_frames=2, fps=1000))
    assert [n for n, _ in frames] == ["camera0_00001", "camera0_00002"]
    with pytest.raises(sources.CameraError):
        list(sources.camera_frames(0, max_frames=3, fps=1000))


def test_camera_unavailable(monkeypatch):
    class Closed:
        def __init__(self, idx):
            pass

        def isOpened(self):
            return False

    monkeypatch.setattr(sources.cv2, "VideoCapture", Closed)
    with pytest.raises(sources.CameraError, match="permission"):
        next(sources.camera_frames(5))


# ---------------------------------------------------------------- reactions
def det(label, region="center"):
    cx = {"left": 0.2, "center": 0.5, "right": 0.8}[region]
    return Detection(label, 0.9, (0, 0, 10, 10), (cx, 0.5), 0.05, region)


@pytest.fixture
def setup():
    c = RobotController(realtime=False, log=EventLog())
    b = Brain(c)
    clock = {"t": 0.0}
    eng = ReactionEngine(b, clock=lambda: clock["t"])
    yield eng, c, clock
    c.close()


def test_person_appearing_triggers_greet_on_their_side(setup):
    eng, c, _clock = setup
    assert eng.step([]) == []
    fired = eng.step([det("person", "left")])
    assert fired[0]["action"] == "greet" and fired[0]["result"]["ok"]
    assert c.log.find("action.started")[0]["args"] == {"arm": "left"}
    c.wait(30)
    assert eng.step([det("person", "left")]) == []  # still present: no repeat


def test_cooldown(setup):
    eng, c, clock = setup
    eng.step([det("person")])
    c.wait(30)
    eng.step([])  # person leaves
    clock["t"] = 5.0
    assert eng.step([det("person")]) == []  # reappears within the 10 s cooldown
    assert c.log.find("vision.cooldown")
    eng.step([])
    clock["t"] = 20.0
    assert eng.step([det("person")])[0]["action"] == "greet"  # cooldown over


def test_busy_robot_skips_instead_of_queueing():
    from assistant.registry import validate

    c = RobotController(realtime=True, log=EventLog())  # realtime: the wave really takes ~6 s
    eng = ReactionEngine(Brain(c))
    c.execute(validate("wave"))
    assert eng.step([det("red_object")]) == []
    assert c.log.find("vision.skip_busy")
    c.close()


def test_reactions_go_through_validation(setup, monkeypatch):
    eng, c, _clock = setup
    from assistant.vision.reactions import Rule

    eng.rules = [Rule("bad", "person", "walk", "walking!")]  # not in registry
    fired = eng.step([det("person")])
    assert fired[0]["result"]["ok"] is False and "not allowed" in fired[0]["result"]["error"]
    assert c.log.find("action.invalid")[0]["origin"] == "vision"


def test_confirm_frames_debounce(setup):
    eng, _c, _clock = setup
    eng.confirm_frames = 2
    assert eng.step([det("person")]) == []  # first sighting: not confirmed yet
    assert eng.step([det("person")])[0]["action"] == "greet"
