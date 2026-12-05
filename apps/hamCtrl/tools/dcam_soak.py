#!/usr/bin/env python3
"""\file dcam_soak.py
\brief Standalone DCAM streaming soak test for diagnosing hamCtrl camera-link failures.
\author Joshua Liberman

Streams from a Hamamatsu camera with the same DCAM wrapper hamCtrl uses, but without
INDI, the shmim, or hamCtrl's threads, and reports when and how the stream fails.

Run the test twice:
- ``--poll-hz 0`` (default): bare stream. A failure here is in the host, driver or hardware.
- ``--poll-hz 1``: adds a thread that reads the same properties as hamCtrl's
  ``refresh_properties()`` once per second. If only this run fails, concurrent property
  reads during capture are the trigger.

Stop hamCtrl first: only one process can open the camera.

Example (from apps/hamCtrl)::

    python3 tools/dcam_soak.py --camera-id 000027 --minutes 30
    python3 tools/dcam_soak.py --camera-id 000027 --minutes 30 --poll-hz 1

Exit status is 0 if the stream ran for the whole time, 1 if it failed, 2 on setup errors.
"""
import argparse
import sys
import threading
import time
import types
from datetime import datetime
from pathlib import Path

# Load dcam.py / dcamapi4.py without importing the xapp.hamCtrl package (which needs INDI).
_PKG_DIR = Path(__file__).resolve().parents[1] / "xapp" / "hamCtrl"
_pkg = types.ModuleType("hamdcam")
_pkg.__path__ = [str(_PKG_DIR)]
sys.modules["hamdcam"] = _pkg
from hamdcam.dcam import Dcam, Dcamapi  # noqa: E402
from hamdcam.dcamapi4 import DCAM_IDPROP, DCAM_IDSTR, DCAMCAP_STATUS, DCAMERR  # noqa: E402

# Properties hamCtrl's update_from_camera() reads every loop() pass.
POLLED_PROPS = (
    DCAM_IDPROP.EXPOSURETIME,
    DCAM_IDPROP.SUBARRAYHSIZE,
    DCAM_IDPROP.SUBARRAYVSIZE,
    DCAM_IDPROP.SUBARRAYHPOS,
    DCAM_IDPROP.SUBARRAYVPOS,
    DCAM_IDPROP.SENSORTEMPERATURE,
    DCAM_IDPROP.DEFECTCORRECT_MODE,
    DCAM_IDPROP.HOTPIXELCORRECT_LEVEL,
    DCAM_IDPROP.SENSORCOOLERSTATUS,
    DCAM_IDPROP.BINNING,
    DCAM_IDPROP.INTERNALFRAMERATE,
    DCAM_IDPROP.IMAGE_WIDTH,
    DCAM_IDPROP.IMAGE_HEIGHT,
    DCAM_IDPROP.IMAGE_PIXELTYPE,
    DCAM_IDPROP.BITSPERCHANNEL,
)


def log(msg):
    """Print ``msg`` with a wall-clock timestamp (to line up with ``dmesg -T``)."""
    print(f"{datetime.now().isoformat(timespec='milliseconds')} {msg}", flush=True)


def errname(err):
    """Format a DCAM error code as its name and hex value."""
    try:
        return f"{DCAMERR(int(err)).name} (0x{int(err) & 0xFFFFFFFF:08X})"
    except (ValueError, TypeError):
        return str(err)


def framestamp_skipped(last_stamp, stamp, frames):
    """Camera frames skipped between two frames, modulo 2^16 (same as hamCtrl's core.framestamp_skipped)."""
    delta = ((int(stamp) - int(last_stamp)) - int(frames)) & 0xFFFF
    return delta - 0x10000 if delta >= 0x8000 else delta


def open_camera(camera_id):
    """Initialize DCAM and open the camera whose CAMERAID or BUS contains ``camera_id``."""
    if not Dcamapi.init():
        log(f"Dcamapi.init() failed: {errname(Dcamapi.lasterr())}")
        return None
    count = Dcamapi.get_devicecount()
    if count is False or count <= 0:
        log("No DCAM devices found")
        return None
    for index in range(count):
        probe = Dcam(index)
        cameraid = str(probe.dev_getstring(DCAM_IDSTR.CAMERAID) or "")
        bus = str(probe.dev_getstring(DCAM_IDSTR.BUS) or "")
        model = str(probe.dev_getstring(DCAM_IDSTR.MODEL) or "")
        log(f"DCAM device [{index}]: MODEL={model} CAMERAID={cameraid} BUS={bus}")
        if not camera_id or camera_id.lower() in (cameraid + " " + bus).lower():
            cam = Dcam(index)
            if not cam.dev_open():
                log(f"dev_open failed: {errname(cam.lasterr())}")
                return None
            return cam
    log(f"No device matched camera_id={camera_id!r}")
    return None


class Poller(threading.Thread):
    """Reads POLLED_PROPS at a fixed rate during capture, like hamCtrl's loop()."""

    def __init__(self, cam, hz):
        super().__init__(daemon=True)
        self.cam = cam
        self.period = 1.0 / hz
        self.stop = threading.Event()
        self.reads = 0
        self.failures = 0

    def run(self):
        while not self.stop.wait(self.period):
            for prop in POLLED_PROPS:
                if self.cam.prop_getvalue(prop) is False:
                    self.failures += 1
                    log(f"poll: prop_getvalue({prop.name}) failed: {errname(self.cam.lasterr())}")
                self.reads += 1


def main():
    """Parse arguments, stream for the requested time, and report the outcome."""
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[1], formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--camera-id", default="", help="CAMERAID/BUS substring (e.g. 000027); empty = first camera")
    parser.add_argument("--minutes", type=float, default=30.0, help="how long to stream (default 30)")
    parser.add_argument("--poll-hz", type=float, default=0.0, help="property reads per second during capture (0 = off)")
    parser.add_argument("--exptime", type=float, default=None, help="exposure time [s] to set (default: camera's)")
    parser.add_argument("--report-sec", type=float, default=10.0, help="seconds between status lines")
    args = parser.parse_args()

    cam = open_camera(args.camera_id)
    if cam is None:
        Dcamapi.uninit()
        return 2
    if args.exptime is not None and not cam.prop_setvalue(DCAM_IDPROP.EXPOSURETIME, args.exptime):
        log(f"Setting exptime failed: {errname(cam.lasterr())}")
    width = cam.prop_getvalue(DCAM_IDPROP.IMAGE_WIDTH)
    height = cam.prop_getvalue(DCAM_IDPROP.IMAGE_HEIGHT)
    exptime = cam.prop_getvalue(DCAM_IDPROP.EXPOSURETIME)
    rate = cam.prop_getvalue(DCAM_IDPROP.INTERNALFRAMERATE)
    log(f"Camera: {width}x{height} exptime={exptime} s internal frame rate={rate} Hz; poll_hz={args.poll_hz}")

    if not cam.buf_alloc(10):
        log(f"buf_alloc failed: {errname(cam.lasterr())}")
        cam.dev_close()
        Dcamapi.uninit()
        return 2
    if not cam.cap_start():
        log(f"cap_start failed: {errname(cam.lasterr())}")
        cam.buf_release()
        cam.dev_close()
        Dcamapi.uninit()
        return 2

    poller = Poller(cam, args.poll_hz) if args.poll_hz > 0 else None
    if poller is not None:
        poller.start()

    start = time.monotonic()
    deadline = start + 60.0 * args.minutes
    next_report = start + args.report_sec
    frames = skipped = lost = timeouts = stamp_errors = 0
    last_count = last_stamp = None
    failure = None
    log("Streaming started")
    try:
        while time.monotonic() < deadline:
            if not cam.wait_capevent_frameready(1000):
                err = cam.lasterr()
                if int(err) == DCAMERR.TIMEOUT:
                    timeouts += 1
                    log("wait_capevent_frameready: TIMEOUT (no frame for 1 s)")
                elif int(err) in (DCAMERR.LOSTFRAME, DCAMERR.MISSINGFRAME_TROUBLE):
                    lost += 1
                else:
                    failure = f"wait_capevent_frameready failed: {errname(err)}"
                    break
            else:
                info = cam.cap_transferinfo()
                if info is False:
                    failure = f"cap_transferinfo failed: {errname(cam.lasterr())}"
                    break
                count = int(info.nFrameCount)
                if count != last_count:
                    ret = cam.buf_getframe(int(info.nNewestFrameIndex))
                    if ret is False:
                        failure = f"buf_getframe failed: {errname(cam.lasterr())}"
                        break
                    stamp = int(ret[0].framestamp)
                    if last_count is not None:
                        gap = framestamp_skipped(last_stamp, stamp, count - last_count)
                        if gap > 0:
                            skipped += gap
                        elif gap < 0:
                            stamp_errors += 1
                    last_count, last_stamp = count, stamp
                    frames += 1

            now = time.monotonic()
            if now >= next_report:
                status = cam.cap_status()
                transferred = last_count or 0
                poll = f" poll_reads={poller.reads} poll_failures={poller.failures}" if poller else ""
                log(
                    f"t={now - start:7.1f}s transferred={transferred} ({transferred / (now - start):.1f} fps) "
                    f"read={frames} skipped={skipped} lost_events={lost} stamp_errors={stamp_errors} "
                    f"timeouts={timeouts} cap_status={status}{poll}"
                )
                if status is False:
                    failure = f"cap_status failed: {errname(cam.lasterr())}"
                    break
                if status != DCAMCAP_STATUS.BUSY:
                    failure = f"capture left BUSY (status={status})"
                    break
                next_report = now + args.report_sec
    except KeyboardInterrupt:
        log("Interrupted")
    finally:
        elapsed = time.monotonic() - start
        if poller is not None:
            # Wait for any in-progress property read: closing the camera under it is unsafe.
            poller.stop.set()
            poller.join()
        cam.cap_stop()
        cam.buf_release()
        cam.dev_close()
        Dcamapi.uninit()

    summary = (
        f"after {elapsed:.1f} s: transferred={last_count or 0} read={frames} skipped={skipped} "
        f"lost_events={lost} stamp_errors={stamp_errors} timeouts={timeouts}"
    )
    if poller is not None:
        summary += f" poll_reads={poller.reads} poll_failures={poller.failures}"
    if failure:
        log(f"FAILED {summary}: {failure}")
        log("Check `dmesg -T | tail -30` for USB messages at this time.")
        return 1
    log(f"PASSED {summary}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
