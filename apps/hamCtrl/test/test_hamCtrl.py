"""\file test_hamCtrl.py
\brief Unit tests for hamCtrl streaming, frame-loss accounting, and camera reconnect.
\author Joshua Liberman

Drives the real ``HamCam`` capture thread and ``loop()`` against a fake DCAM camera
(``FakeDcam``), so no Hamamatsu hardware or ``libdcamapi.so`` is needed. Run from the
repository with ``pytest apps/hamCtrl/test``. numpy, purepyindi2, xconf and magaox must be
importable; ImageStreamIOWrap, magpyx and the DCAM library are stubbed when absent
because the tests never touch them.
"""
import ctypes
import logging
import os
import sys
import threading
import time
import types
from pathlib import Path
from unittest import mock

import pytest

np = pytest.importorskip("numpy")
pytest.importorskip("purepyindi2")
pytest.importorskip("xconf")
pytest.importorskip("magaox.indi.device")

# Import from apps/hamCtrl, like apps/aoSim/test/test_aoSim.py does.
APP_DIR = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(APP_DIR))

for _name in ("ImageStreamIOWrap", "magpyx", "magpyx.utils"):
    try:
        __import__(_name)
    except ImportError:
        sys.modules[_name] = mock.MagicMock()

# dcamapi4 loads libdcamapi.so at import time; the tests replace every DCAM call.
_real_load_library = ctypes.cdll.LoadLibrary
if not os.path.exists("/usr/local/lib/libdcamapi.so"):
    ctypes.cdll.LoadLibrary = lambda name, *a, **k: (
        mock.MagicMock() if "dcamapi" in str(name) else _real_load_library(name, *a, **k)
    )
try:
    from xapp.hamCtrl import core
    from xapp.hamCtrl.dcamapi4 import DCAM_IDPROP, DCAM_PIXELTYPE, DCAMCAP_STATUS, DCAMERR
finally:
    ctypes.cdll.LoadLibrary = _real_load_library

from purepyindi2 import constants

## \cond HAMCTRL_TEST_HARNESS


class Err(int):
    """DCAM error code with the ``is_timeout()`` helper the app uses."""

    def is_timeout(self):
        return int(self) == DCAMERR.TIMEOUT


class FakeLink:
    """State of the simulated camera and its USB link, shared by FakeDcam/FakeDcamapi."""

    def __init__(self):
        self.connected = True
        self.opens = 0
        self.props = {
            int(DCAM_IDPROP.IMAGE_WIDTH): 4.0,
            int(DCAM_IDPROP.IMAGE_HEIGHT): 4.0,
            int(DCAM_IDPROP.SUBARRAYHSIZE): 4.0,
            int(DCAM_IDPROP.SUBARRAYVSIZE): 4.0,
            int(DCAM_IDPROP.IMAGE_PIXELTYPE): float(DCAM_PIXELTYPE.MONO16),
            int(DCAM_IDPROP.BITSPERCHANNEL): 16.0,
        }
        self.frame_count = 0  # frames transferred to the host (DCAM nFrameCount)
        self.stamp = 0  # camera framestamp of the latest frame read out
        self.newest_stamp = 0  # framestamp of the newest transferred frame
        self.waits = 0
        self.lose_every = 0  # every Nth frame is lost on the link (LOSTFRAME), 0 = never


LINK = FakeLink()


class FakeDcamapi:
    """Stand-in for ``dcam.Dcamapi``: one camera, present while the link is connected."""

    @classmethod
    def init(cls):
        return LINK.connected

    @classmethod
    def uninit(cls):
        return True

    @classmethod
    def get_devicecount(cls):
        return 1 if LINK.connected else 0

    @classmethod
    def lasterr(cls):
        return Err(DCAMERR.NOCONNECTION)


class FakeDcam:
    """Stand-in for ``dcam.Dcam`` producing one 4x4 uint16 frame per frame-ready wait."""

    def __init__(self, index=0):
        self.err = Err(0)
        self.busy = False

    def _fail(self, code=DCAMERR.NOCONNECTION):
        self.err = Err(code)
        return False

    def lasterr(self):
        return self.err

    def dev_open(self):
        LINK.opens += 1
        return True

    def dev_close(self):
        return True

    def dev_getstring(self, idstr):
        return "S/N: 000027"

    def prop_getvalue(self, idprop):
        if not LINK.connected:
            return self._fail()
        return LINK.props.get(int(idprop), 1.0)

    def prop_setvalue(self, idprop, value):
        if not LINK.connected:
            return self._fail()
        LINK.props[int(idprop)] = float(value)
        return True

    def prop_getattr(self, idprop):
        return False

    def prop_getnextid(self, *args, **kwargs):
        return False

    def prop_getvaluetext(self, *args, **kwargs):
        return False

    def cap_start(self):
        if not LINK.connected:
            return self._fail()
        self.busy = True
        return True

    def cap_stop(self):
        self.busy = False
        return True

    def cap_status(self):
        if not LINK.connected:
            return self._fail()
        return DCAMCAP_STATUS.BUSY if self.busy else DCAMCAP_STATUS.READY

    def wait_capevent_frameready(self, timeout_ms):
        time.sleep(0.001)
        if not LINK.connected:
            return self._fail()
        if not self.busy:
            return self._fail(DCAMERR.ABORT)
        LINK.waits += 1
        LINK.stamp += 1
        if LINK.lose_every and LINK.waits % LINK.lose_every == 0:
            return self._fail(DCAMERR.LOSTFRAME)  # read out, never transferred
        LINK.frame_count += 1
        LINK.newest_stamp = LINK.stamp
        return True

    def cap_transferinfo(self):
        if not LINK.connected:
            return self._fail()
        return types.SimpleNamespace(nFrameCount=LINK.frame_count, nNewestFrameIndex=LINK.frame_count % 10)

    def buf_alloc(self, nframes):
        return True if LINK.connected else self._fail()

    def buf_release(self):
        return True

    def buf_getframe(self, index):
        frame = types.SimpleNamespace(framestamp=LINK.newest_stamp)
        return frame, np.zeros((4, 4), dtype=np.uint16)


class Cfg:
    """Minimal HamCamConfig values."""

    camera_id = ""
    shmim_name = "hamtest"
    data_dir = "/tmp"
    exptime = 0.01
    binning = 1.0
    hpos = 0
    vpos = 0
    hsize = 4
    vsize = 4
    defectCorrect_Mode = 2.0
    bitdepth = 0


def make_device():
    """Build a HamCam with real INDI properties and the fake DCAM, without XDevice startup."""
    global LINK
    LINK = FakeLink()
    dev = object.__new__(core.HamCam)
    dev.name = "camtest"
    dev.config = Cfg()
    dev.log = logging.getLogger("camtest")
    dev._telem_file = mock.MagicMock()  # closed by XDevice.__del__
    dev.properties = {}
    dev.add_property = lambda prop, callback=None: dev.properties.__setitem__(prop.name, prop)
    dev.update_property = lambda prop: None
    dev.define_property = lambda prop: None
    dev.camstream = None
    dev._ensure_camstream = lambda: True
    dev._stream_lock = threading.RLock()
    dev._stream_stop = threading.Event()
    dev._camera_lost = threading.Event()
    dev._stream_fault = threading.Event()
    dev._resume_streaming = False
    dev._resume_settings = None
    dev._stream_restarts = 0
    dev._reset_acq_stats()
    dev._acq_stats_logged = {key: 0 for key in core.ACQ_STATS_PROBLEMS}
    dev._acq_stats_last_warn = 0.0
    dev.th = None
    dev.shmim_name = "hamtest"
    dev._init_properties()
    return dev


def wait_until(cond, timeout=2.0):
    """Poll ``cond`` until it is true or ``timeout`` seconds pass; return its last value."""
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if cond():
            return True
        time.sleep(0.01)
    return cond()


def streaming_on(dev):
    """Toggle streaming On through the INDI callback, as a user would."""
    dev.handle_streaming(dev.properties["streaming"], {"toggle": constants.SwitchState.ON})


def streaming_off(dev):
    """Toggle streaming Off through the INDI callback."""
    dev.handle_streaming(dev.properties["streaming"], {"toggle": constants.SwitchState.OFF})


@pytest.fixture
def dev(monkeypatch):
    """A HamCam using the fake DCAM, with the camera opened by loop()."""
    monkeypatch.setattr(core, "Dcam", FakeDcam)
    monkeypatch.setattr(core, "Dcamapi", FakeDcamapi)
    device = make_device()
    device.loop()
    assert device.cam is not None
    yield device
    device.teardown()


## \endcond


def test_framestamp_skipped():
    """framestamp_skipped() counts gaps modulo 2^16 and flags backwards advances."""
    assert core.framestamp_skipped(10, 11, 1) == 0
    assert core.framestamp_skipped(10, 15, 2) == 3
    assert core.framestamp_skipped(0xFFFE, 0x0001, 3) == 0  # 16-bit wrap
    assert core.framestamp_skipped(0x1FFFE, 0x20001, 1) == 2  # 32-bit stamp, low 16 bits
    assert core.framestamp_skipped(10, 11, 3) == -2


def test_account_frame_counts_dropped_skipped_and_errors(dev):
    """_account_frame() splits gaps into dropped (superseded), skipped (never transferred) and errors."""
    dev._account_frame(None, None, 1, 1)  # first frame of a stream: no baseline
    dev._account_frame(1, 1, 4, 4)  # 3 transferred, newest published: 2 dropped
    dev._account_frame(4, 4, 5, 7)  # 1 transferred, stamp +3: 2 skipped
    dev._account_frame(5, 7, 7, 8)  # 2 transferred, stamp +1: error (and 1 dropped)
    assert dev._acq_stats["dropped"] == 3
    assert dev._acq_stats["skipped"] == 2
    assert dev._acq_stats["stamp_errors"] == 1


def test_stream_runs_uninterrupted(dev):
    """With a healthy link, the stream publishes frames continuously with no loss, faults or restarts."""
    streaming_on(dev)
    assert wait_until(lambda: dev._acq_stats["frames"] >= 200)
    for _ in range(3):
        dev.loop()
    assert dev.th.is_alive() and dev.streaming
    assert not dev._stream_fault.is_set() and not dev._camera_lost.is_set()
    stats = dev._acq_stats
    assert stats["skipped"] == 0 and stats["lost_events"] == 0 and stats["stamp_errors"] == 0
    assert stats["reconnects"] == 0
    assert LINK.opens == 1


def test_lost_frames_counted_without_stopping_stream(dev):
    """LOSTFRAME wait results are counted and skipped frames measured, while capture keeps running."""
    LINK.lose_every = 5
    streaming_on(dev)
    assert wait_until(lambda: dev._acq_stats["lost_events"] >= 10)
    thread = dev.th
    dev.loop()
    assert dev.th is thread and thread.is_alive()  # never restarted
    assert not dev._stream_fault.is_set()
    assert dev._acq_stats["skipped"] >= dev._acq_stats["lost_events"] - 1
    assert dev._acq_stats["frames"] > 0


def test_frame_loss_warning_is_rate_limited(dev, caplog):
    """_publish_acq_stats() publishes acq_stats and logs new frame loss at most every ACQ_STATS_WARN_INTERVAL_SEC."""
    caplog.set_level(logging.WARNING, logger="camtest")
    dev._acq_stats["skipped"] = 3
    dev._publish_acq_stats(now=100.0)
    dev._acq_stats["skipped"] = 5
    dev._publish_acq_stats(now=105.0)  # within the interval: no new warning
    dev._acq_stats["dropped"] = 50  # superseded frames alone never warn
    dev._publish_acq_stats(now=200.0)
    warnings = [r for r in caplog.records if r.getMessage().startswith("Frames skipped")]
    assert len(warnings) == 2
    assert "Frames skipped: 3 " in warnings[0].getMessage()
    assert "Frames skipped: 2 " in warnings[1].getMessage()
    assert dev.properties["acq_stats"]["skipped"] == 5
    assert dev.properties["acq_stats"]["dropped"] == 50


def test_connection_loss_reconnects_and_resumes(dev):
    """NOCONNECTION mid-stream closes the camera, reopens it with runtime settings, and resumes streaming."""
    streaming_on(dev)
    assert wait_until(lambda: dev._acq_stats["frames"] > 10)
    LINK.props[int(DCAM_IDPROP.EXPOSURETIME)] = 0.5  # runtime change, differs from config 0.01
    dev.loop()  # refresh caches exptime=0.5

    LINK.connected = False
    assert wait_until(lambda: not dev.th.is_alive())
    assert dev._camera_lost.is_set()
    dev.loop()  # close the lost camera
    assert dev.cam is None and dev._resume_streaming
    dev.loop()  # still unplugged: reopen fails, retried next pass
    assert dev.cam is None

    LINK.connected = True
    LINK.props[int(DCAM_IDPROP.EXPOSURETIME)] = 1.0  # camera power-on default
    dev.loop()  # reopen, restore, resume
    assert dev.cam is not None and LINK.opens == 2
    assert LINK.props[int(DCAM_IDPROP.EXPOSURETIME)] == 0.5
    assert dev.streaming and dev.th.is_alive()
    assert wait_until(lambda: dev._acq_stats["frames"] > 10)
    assert dev._acq_stats["reconnects"] == 1


def test_unexpected_capture_stop_restarts_stream(dev):
    """Capture leaving BUSY without a pause request is restarted by loop()."""
    streaming_on(dev)
    assert wait_until(lambda: dev._acq_stats["frames"] > 0)
    dev.cam.busy = False
    assert wait_until(lambda: dev._stream_fault.is_set())
    assert not dev._camera_lost.is_set()
    dev.loop()
    assert dev.streaming and dev.th.is_alive()
    assert wait_until(lambda: dev._acq_stats["frames"] > 0)


def test_idle_connection_loss_detected(dev):
    """A connection loss while not streaming is caught by the property refresh; streaming stays off."""
    streaming_off(dev)
    LINK.connected = False
    dev.loop()
    assert dev._camera_lost.is_set()
    dev.loop()
    assert dev.cam is None and not dev._resume_streaming
    LINK.connected = True
    dev.loop()
    assert dev.cam is not None and not dev.streaming


def test_streaming_off_cancels_pending_resume(dev):
    """Turning streaming off while a reconnect is pending stops the reconnect from resuming it."""
    streaming_on(dev)
    assert wait_until(lambda: dev._acq_stats["frames"] > 0)
    LINK.connected = False
    assert wait_until(lambda: dev._camera_lost.is_set())
    dev.loop()
    assert dev._resume_streaming
    streaming_off(dev)
    LINK.connected = True
    dev.loop()
    assert dev.cam is not None and not dev.streaming
