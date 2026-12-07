# Task Description
The Hamamatsu Orca Fire image stream is failing after a few seconds.

## Problem Statement
- The Orca Fire image stream crashes within a few seconds of being toggled to the "On" state.
## Discussion
- Identify the source of the stream failure
- Handle any dropped frames in the stream without killing the stream outright

- the specific error message is:

``
2026-12-04T01:02:11.899032000 INFO Capture left BUSY state (status=False lasterr=-2147479801) (camfire:stream_thread:1429)
INFO:camfire:Capture left BUSY state (status=False lasterr=-2147479801)

``

## Requirements
- Camera should be able to stream continuously without any pauses when toggled to the "On" state
## Tests and Metrics
- Add test to verify that the Orca Fire can run uninterrupted
## Scope and Caveats

# Instructions to Agent
<!-- Specific instructions for the agent.  Below is our standard, but you can modify it as needed. -->

Analyze the above task and create a plan to implement a solution.  Document your findings below under "Agent Findings and Plan".  The comments under each heading provide guidance.  Keep this document up to date as you work.

Review AGENTS.md.  Do not alter any text above the "Agent Findings and Plan" below.  Do not begin implementation until the user has reviewed the plan and answered any questions.

# Agent Findings and Plan
<!-- This section will be filled out by the agent -->

## Task Summary
The `hamCtrl` capture thread (device `camfire`, ORCA-Fire on USB) exits and never restarts.
The logged `lasterr=-2147479801` is `0x80000F07` = `DCAMERR.NOCONNECTION` ("HDCAM lost
connection to camera"), and `status=False` means the `dcamcap_status()` call itself failed.
So the DCAM driver lost its link to the camera; the stream thread was only the messenger.

Before this work, any exit of `stream_thread()` left a dead stream behind:
- `streaming.toggle` stayed On while no frames arrived.
- `loop()` never noticed, and nothing reopened the camera.
- The once-per-loop `refresh_properties()` kept publishing failed reads (`False`) as values.

The fix makes the app recover on its own instead of dying:
- On `NOCONNECTION` (from the stream thread, `buf_alloc`, or the periodic property read),
  `loop()` closes the camera and reopens it.
- On reopen it restores the **runtime** settings (ROI, exposure, binning, defect mode, bit
  depth) instead of the config values, then resumes streaming if it was on.
- Any other capture exit that was not requested restarts the stream. After
  `MAX_STREAM_RESTARTS` (5) attempts in a row with no frame, streaming is turned Off.

## Key Assumptions
- The connection loss originates outside the app logic. The exao0 dmesg (see Execution Notes,
  2026-12-04 USB analysis) points to a host USB transfer failure followed by a device reset,
  most likely caused by the usbfs memory limit. App-side recovery is a safety net; the real fix
  is the host USB configuration (R5).
- The plan says the stream fails "within a few seconds"; the user reported about 5 minutes.
  The fix does not depend on the interval.
- On reconnect, the user's last runtime settings should take precedence over the config file.
- Turning `streaming.toggle` Off while a reconnect is pending cancels the automatic resume.

## Requirements
- R1: Identify the source of the stream failure. Done: `DCAMERR.NOCONNECTION`, raised when the
  camera's USB device was reset after a stalled transfer (exao0 dmesg). Most likely cause: the
  16 MB usbfs limit, smaller than one full frame. Confirmation pending the R5 host test.
- R2: A lost camera link must not kill the stream permanently. Done: automatic close, reopen,
  settings restore, and stream resume.
- R3: Other unrequested capture exits must restart the stream. Done, with a cap of
  `MAX_STREAM_RESTARTS`.
- R4: Dropped frames must not kill the stream; count them, publish to INDI, and log at a rate
  limit (user, 2026-12-04). Done, modeled on orcaCtrl's `acq_stats`:
  - `LOSTFRAME` (0x80000301) and `MISSINGFRAME_TROUBLE` (0x80000F06) wait results are counted
    as `lost_events` and capture continues.
  - Framestamp gaps against DCAM's transfer count are counted as `skipped`; backwards
    advances as `stamp_errors`.
  - Frames superseded before publishing are counted as `dropped`. They are not logged,
    because publishing only the newest frame supersedes frames by design.
  - The read-only `acq_stats` property is published every `loop()` pass. New losses are
    logged at most every 10 s (`ACQ_STATS_WARN_INTERVAL_SEC`).
- R5: Continuous streaming while On, with no multi-second gaps. A few-second recovery gap is
  **not acceptable** (user, 2026-12-04), so the USB link must not fail. Fix: raise
  `usbcore.usbfs_memory_mb` on exao0 (procedure below). **Not sufficient (user, 2026-12-04):**
  with the limit at 1000 MB and this branch installed, the stream still fails and reconnects.
  The next step is the A/B soak test in Execution Notes. **Resolved (user, 2026-12-04):**
  moving the camera to a different USB port on exao0 fixed the stream failures.
- R6: Test that the camera can run uninterrupted. Done:
  `apps/hamCtrl/test/test_hamCtrl.py` (layout approved by user, 2026-12-04). Nine tests drive
  the real `HamCam` against a fake DCAM, covering:
  - steady streaming;
  - lost frames tolerated without a restart;
  - rate-limited loss warnings;
  - reconnect with settings restored;
  - restart after an unexpected stop;
  - idle loss detection;
  - Off cancelling a pending resume.
  The hardware soak test is part of the R5 procedure.
- R7 (2026-12-07): Frames are still dropped after the USB port fix, even at a 1024x1024 ROI
  (user). **Proposed fixes F1-F5 below, not implemented; waiting for review.**

## Round 2 (2026-12-07): frame drops after the USB fix
### Findings in the current code
- `stream_thread()` publishes only the **newest** frame per frame-ready wait. Any stall longer
  than one frame period means superseded frames are never published. They are counted as
  `dropped`, and by design never logged. At 1024x1024 with the 8.65 ms default exposure the
  camera runs at up to about 115 fps, so a stall of more than about 9 ms loses frames.
- The DCAM buffer is fixed at `buf_alloc(10)`, about 87 ms at 115 fps. Even if every frame
  were drained, a stall of that length would overrun it.
- Each frame costs three passes over the pixels, plus two property reads (`buf_getframe()` in
  the vendor wrapper re-reads FRAMEBUNDLE_MODE and NUMBEROF_VIEW on every call):
  1. `np.zeros` allocates and zeroes a new array;
  2. `dcambuf_copyframe` copies the frame into it;
  3. `ImageStream.write` copies it into the shmim.
- Every second, `loop()` reads about 20 camera properties through DCAM and publishes about 20
  INDI properties. The INDI work holds the Python GIL, which stalls the stream thread. The
  reads also add USB control traffic during capture.
- orcaCtrl, the C++ app for the same camera family, avoids all of these:
  - it drains every frame in order;
  - it sizes the buffer with `orcaBufferFrames()` (seconds of frames, capped by memory);
  - it locks frames with `dcambuf_lockframe()` instead of allocating and copying;
  - it counts `dropped` only for real buffer overruns.
- Not drops: TOC's viewer gets camfire through `mzmqServerTIC`, which has `fpsTgt=10` (and
  `mzmqServerTIC_Remote` has `fpsTgt=1`). rtimv on exao6 therefore shows at most about 10 fps
  by design, regardless of the camera rate.
- 1024x1024 at about 115 fps is still about 240 MB/s over USB. If the drops are camera to
  host (`skipped` or `lost_events`), the link is still near its limit.

### Proposed fixes (in order)
- F0 Diagnose first, with no code change. While streaming at 1024x1024, read
  `camfire.acq_stats` and `camfire.frame_rate` and note which counter grows:
  - `dropped`: the host is too slow or stalling. F1-F4 apply.
  - `skipped` or `lost_events`: frames are lost between camera and host. F5 applies.
  - `reconnects`: the link is still resetting. Return to the R5 investigation.
  Also say where the drops were observed (acq_stats, streamWriter, rtimv on exao6).
- F1 Publish every frame. Keep a running frame index and, after each wait, copy and write
  every frame from the last published one up to DCAM's `nFrameCount`, indexing the buffer by
  `n % buffer_frames`. Count `dropped` only when the backlog exceeds the buffer minus a safety
  margin (as orcaCtrl's `c_ringMargin`), skipping ahead to the newest frames. `dropped` then
  becomes real loss and is logged, rate limited, like the others.
- F2 Size the DCAM buffer by time. Allocate enough for about 1 s at the current frame rate,
  at least 10 frames, capped at about 2 GB, using a Python port of `orcaBufferFrames()`.
  For example, 1024x1024 x 2 B at 115 fps is 115 frames, about 240 MB; full frame at 15.8 fps
  is 16 frames, about 336 MB. Recompute in `start_stream()`, which already runs after every
  ROI or exposure change.
- F3 Cut per-frame overhead.
  - Add a `Dcam.buf_copyframe_into(index, out)` helper that copies into a buffer allocated
    once per stream. It skips the two property reads and the per-frame allocation.
  - If magpyx/ImageStreamIO allows it, copy straight into the shmim buffer and post the
    semaphores, removing one more copy.
  - Optional: zero-copy with `dcambuf_lockframe()`, as orcaCtrl does.
- F4 Quieter loop while streaming. While `streaming` is On:
  - read only temperature and cooler status, every 5 s;
  - skip the ROI, exposure, binning, bit-depth and defect-mode reads, whose cached values are
    already updated by the INDI setters;
  - publish INDI properties only when their values change.
  This reduces both GIL stalls and USB control traffic during capture.
- F5 If the losses are camera to host (`skipped` or `lost_events`):
  - check the port speed with `lsusb -t` (5000M or 10000M);
  - reduce bandwidth: 8-bit output (`bitdepth` 8), a lower frame rate (longer exposure), or a
    smaller ROI;
  - add ROI and bit-depth options to `tools/dcam_soak.py` to reproduce the loss without
    hamCtrl.
- Tests: extend `test_hamCtrl.py` with a fake camera that delivers bursts faster than the
  stream thread reads. Check that F1 publishes every frame with `dropped` 0 while the backlog
  fits in the buffer, and counts overruns when it doesn't. Add a unit test for the
  buffer-size function.

## Questions and Points of Clarification
1. R4: answered (user, 2026-12-04): count, publish to INDI, rate-limited logging.
2. R6: answered (user, 2026-12-04): the test layout is OK.
3. R5: answered (user, 2026-12-04): a few-second gap is not acceptable; fix the USB link.
4. Rule #12 branch naming: the git user is `joshua-liberman` but the local username and the
   existing branch are `jliberman`. I used the existing `jliberman/orcafire-framedrop`.
5. Rule #8 asks for `clang-format`, which does not apply to Python, and `hamCtrl` has no Python
   formatter configured. No formatter was run.
6. Rule #20 (`tests/groups.dox`, `TEST_CASE` Doxygen blocks) is written for C++ Catch2 tests.
   For this pytest file I followed its intent: a `\file` docstring, a docstring on every test,
   and the harness wrapped in `\cond`/`\endcond`. It is not added to `groups.dox`.
7. Should the upstream Hamamatsu USB3 install (`hamamatsu-usb3-el9-install.md` /
   `install_usb3_el9.sh` in the MagAOX repo) set `usbfs_memory_mb`? It deliberately does not,
   saying to raise it only if frames are lost; this failure is that evidence.
   Answered (user, 2026-12-04): no, do not update the USB3 install script. The setting is
   documented in `apps/hamCtrl/README.md` and applied by hand on hosts running hamCtrl.
8. Round 2 F0: which `acq_stats` counter grows at 1024x1024 (`dropped`, `skipped`,
   `lost_events`, or `reconnects`), what `frame_rate` reads, and where were the drops seen?
9. Round 2: approve F1-F4 (host-side fixes) for implementation, plus F5 if the F0 data
   shows camera-to-host loss? The buffer-memory cap in F2 (about 2 GB) is also open to choice.

## Follow-up and Edge Cases
- If raising usbfs memory does not stop the resets, next suspects in order:
  1. Concurrent DCAM property polling while streaming. `refresh_properties()` makes about 20
     control transfers per second alongside the bulk stream; this could be throttled while
     streaming.
  2. The DCAM USB library running on `libusb-compat-0.1` over libusb-1.0 on EL9. Hamamatsu
     tests only Ubuntu 26.04 and Debian 13. Its unclaimed use of interface 2 shows up in dmesg.
  3. The physical path. Check `lsusb -t` for a direct 5000M root-hub port, then try a
     different cable or port.
  4. A second `hamCtrl` instance on exao0, whose repeated `Dcamapi.init()`/`uninit()`
     retries could disturb the streaming camera.
- `loop()` blocks during reopen; on the resurrector branch that also pauses heartbeats. A slow
  reopen could trip the resurrectee timeout.
- `Dcam.__lasterr` in the vendor wrapper is shared across threads and never cleared, so a logged
  error can occasionally belong to the other thread's call. Detection of `NOCONNECTION` is
  unaffected in practice.
- If the camera is lost again during the reopen itself, values not yet read back fall back to
  config in the next settings snapshot.
- Already present before this work: if a stream thread does not exit within the 2 s join in
  `_pause_stream_locked()`, `start_stream()` can end up with two capture threads.
- `CameraStreamThread` is an unused prototype; left as is.
- INDI callbacks (setters, `handle_streaming`) can call DCAM from another thread while
  `_recover_lost_camera()` closes the camera. Closing under an in-progress call may corrupt
  the vendor library's heap, as in the `munmap_chunk` abort seen in soak run B. Consider
  serializing DCAM access with a lock around `dev_close()`.

## Execution Notes
- 2026-12-04: Note on ordering: the reconnect implementation was done before this plan was
  filled in, in response to the direct prompt "Please ensure that this issue is resolved". The
  plan was written afterwards to record it; R4 and R6 wait for review per the instructions above.
- Decoded `-2147479801` to `0x80000F07` = `DCAMERR.NOCONNECTION` (`dcamapi4.py`).
- Built on an uncommitted first pass already in the working tree (NOCONNECTION detection plus
  basic reconnect) and extended it in `apps/hamCtrl/xapp/hamCtrl/core.py`:
  - `_apply_config_camera_settings()` became `_apply_camera_settings(settings, source)`, plus
    `_config_camera_settings()` and `_snapshot_camera_settings()`.
    `_init_camera(settings=None)` restores a snapshot when one is given; config values remain
    the default.
  - `stream_thread()` reports every exit it was not asked for via `_report_stream_fault()`,
    which sets `_stream_fault` and also `_camera_lost` for NOCONNECTION. A good frame resets
    `_stream_restarts`.
  - `loop()` order of precedence: recover a lost camera, reopen and resume, restart a faulted
    stream, then refresh properties.
  - `update_from_camera()` checks for connection loss on the first read and returns `False`
    without overwriting cached settings; `refresh_properties()` skips publishing in that case.
  - `start_stream()` clears a stale fault and flags NOCONNECTION from `buf_alloc`.
    `handle_streaming()` Off cancels a pending resume; On resets the restart counter.
- Verification: `py_compile` passes. numpy, DCAM and the MagAO-X packages are not available
  in the dev WSL environment, so the real `HamCam` code was run against stubbed modules and a
  fake DCAM that drops its connection mid-stream. All 15 scenario checks passed:
  - the drop is detected and the camera closes;
  - reopen retries while the camera is unplugged;
  - on reconnect the runtime hsize is restored (not config) and streaming resumes;
  - an unexpected stop triggers an automatic restart;
  - a loss while idle is detected, and streaming stays Off after reconnect.
  Not yet tested on hardware.
- Documentation pass (AGENTS.md rule 15): file-level `\file`/`\brief`/`\author` docstring and
  docstrings on every function in `core.py`, committed separately per rule 19.
- 2026-12-04, answers received (R4, R6, R5 above). Implemented R4 and R6:
  - `core.py`:
    - module-level `framestamp_skipped()` (a 16-bit port of orcaCtrl's
      `orcaFramestampSkipped()`) and the constants `ACQ_STATS_ELEMENTS`,
      `ACQ_STATS_PROBLEMS`, `ACQ_STATS_WARN_INTERVAL_SEC`;
    - the `_acq_stats` counters and the read-only `acq_stats` INDI property;
    - `stream_thread()` now reads `cap_transferinfo()` and then `buf_getframe(newest)` in
      place of `buf_getlastframedata()`, so each frame's framestamp lines up with the
      transfer count; lost-frame wait results continue capture;
    - new methods `_account_frame()`, `_publish_acq_stats()` (called from `loop()`),
      `_reset_acq_stats()` (called from `start_stream()`) and `_is_frame_loss()`;
      `_recover_lost_camera()` counts `reconnects`.
  - `test/test_hamCtrl.py`: 9 tests, all passing 10 runs out of 10. Run in a scratch venv
    with real numpy, purepyindi2, xconf and repo `magaox-python`; ImageStreamIOWrap, magpyx
    and `libdcamapi.so` were stubbed, which the test does automatically when they are absent.
- 2026-12-04, USB analysis of the exao0 `dmesg -T` (camera C16240-20UP, 0661:1454, S/N 000027,
  bus 4 port 2):
  - `14:48:52` enumerated as device 19. The kernel disabled LPM itself ("LPM exit latency is
    zeroed"), so LPM is ruled out.
  - `15:26:41` `usbfs: process 164260 (hamCtrl) did not claim interface 2 before use`. The
    DCAM USB library touched a new interface, apparently an error path.
  - `15:26:47` `reset SuperSpeed USB device number 19`, 6 s later, consistent with a transfer
    timeout followed by a reset. There is **no `USB disconnect`**: the link stayed up and the
    device was reset in place. This reset is the `NOCONNECTION` hamCtrl sees.
  - `15:26:47-48` repeated `interface 0 claimed by usbfs while 'hamCtrl' sets config #1`:
    DCAM retrying configuration while its old session still holds interface 0. hamCtrl's
    `_recover_lost_camera()` releases it with `dev_close()` and `Dcamapi.uninit()` before
    reopening.
  - Conclusion: transfers stalled, not the cable. One full frame (4432 x 2368 x 2, about
    21 MB) exceeds the default 16 MB usbfs limit, which upstream's EL9 install left
    unchanged. When the app falls behind and more URBs are queued, a submit fails with
    ENOMEM, which the kernel does not log. That fits "streams for minutes, then fails".
- R5 fix procedure for exao0 (user runs; also documented in `apps/hamCtrl/README.md`):
  1. `cat /sys/module/usbcore/parameters/usbfs_memory_mb` (expect 16).
  2. `echo 1000 | sudo tee /sys/module/usbcore/parameters/usbfs_memory_mb` (takes effect now).
  3. `sudo grubby --update-kernel=ALL --args="usbcore.usbfs_memory_mb=1000"` (persistent;
     usbcore is built into the EL9 kernel, so `modprobe.d` would not work).
  4. Deploy this branch, restart hamCtrl, and stream full frame at the operating frame rate
     for at least 30 minutes (6x the old time to failure).
  5. Pass if `acq_stats.reconnects` = 0, `skipped` = 0, `lost_events` = 0, and
     `dmesg -T | grep "usb 4-2"` shows no new `reset`. Then check that the setting survives a
     reboot.
- 2026-12-04, usbfs result: `usbfs_memory_mb` reads 1000 on exao0, with this branch installed
  and hamCtrl restarted, but streaming still fails and reconnects. usbfs memory is therefore
  not the cause, or not the only one. Correction to the dmesg analysis above: the kernel prints
  `did not claim interface N before use` only the first time a process uses an interface, so
  the 15:26:41 line may simply mark hamCtrl (re)opening the camera, not an error path.
  What still holds: the device was reset in place, with no disconnect, after which DCAM
  reports NOCONNECTION.
- Added `apps/hamCtrl/tools/dcam_soak.py`: a standalone DCAM stream using hamCtrl's wrapper,
  with no INDI, shmim or hamCtrl threads, reporting the same frame accounting as `acq_stats`
  plus the exact failing call and a wall-clock time to compare against `dmesg -T`. A/B
  procedure on exao0 (stop hamCtrl first):
  - A: `python3 tools/dcam_soak.py --camera-id 000027 --minutes 30`, a bare stream. If it
    fails, the cause is the host, driver or hardware (next: libusb-compat on EL9,
    `lsusb -t`, cable and port, comparing with orcaCtrl).
  - B: the same with `--poll-hz 1`, which adds hamCtrl's property reads during capture. If
    only B fails, the trigger is concurrent property reads; fix in hamCtrl by not polling the
    camera while streaming (or serializing DCAM calls).
  - Smoke-tested here with the unit-test fake DCAM: it passes on a healthy link, counting lost
    frames without stopping, and fails with `NOCONNECTION` and a timestamp when the link drops.
- 2026-12-04, soak results on exao0 (camera at power-on settings: 4432x2368, exptime 8.65 ms,
  internal frame rate 15.8 Hz):
  - A, bare stream: **failed**. 0 frames, 10 x 1 s timeouts, then `cap_status`
    NOCONNECTION. Property polling is ruled out as the trigger.
  - B, `--poll-hz 1`: 22 frames in about 6 s (about 4 fps against 15.8 Hz), then timeouts
    and FAILREADCAMERA on the temperature and cooler properties, then NOCONNECTION. The tool
    aborted on exit with `munmap_chunk(): invalid pointer`.
  - The `dmesg -T` clock runs about 59 s behind the tool's clock (each run's first
    "did not claim interface 2" line matches its camera open). Mapped onto the tool's times:
    - A: device reset at stream start, then about 10 rejected set-config attempts, and
      another reset when the tool closed the camera.
    - B: reset 6 s after start, matching the first timeout. Same 6 s pattern as the original
      15:26 event.
  - Interpretation:
    - The host receives frames far below the camera's rate (full frame at 15.8 Hz is about
      330 MB/s, near the practical USB 3.0 limit), and the device is then reset.
    - After each reset the vendor library fails to reconfigure the camera: set-config is
      rejected (EBUSY) while it still holds interface 0. Only a full close and reopen
      recovers, which hamCtrl now does.
    - B's `skipped=46940` and `stamp_errors=5` are most likely the framestamp restarting
      after the reset, not real gaps.
  - The abort on exit may come from the tool: the poller join timed out after 2 s, so
    `dev_close()` could run during a property read. Fixed: join without a timeout. The same
    hazard exists in hamCtrl if an INDI callback calls DCAM during `_recover_lost_camera()`;
    see Follow-up.
  - Next tests, all run by the user on exao0:
    1. Power-cycle the camera (A failed from the start, possibly after the earlier resets
       left it in a bad state).
    2. Bandwidth A/B with 1 s status lines:
       - default rate: `--report-sec 1`;
       - about 4 Hz (about 84 MB/s): `--exptime 0.25 --report-sec 1`.
       If the low rate streams cleanly and the full rate fails, the cause is USB throughput.
    3. Collect `lsusb -t`, `lspci -nn | grep -i usb`, and kernel messages with accurate
       times: `journalctl -k -o short-iso-precise --since "-30 min"`.
- 2026-12-04, resolution: the user moved the camera to a different USB port on exao0 and the
  stream no longer fails. This fits the soak results: frames arrived well below the camera's
  rate, then the device was reset. The original port or its controller could not sustain
  full-frame throughput. Recommendation: keep the camera on that port, and note the port on
  the exao0 hardware record. `usbfs_memory_mb=1000` was left in place; it is harmless and
  recommended for USB3 cameras.

- 2026-12-07, xsup password prompt (user request): `xctrl` (and `resuctrl`) restart apps,
  including hamCtrl, through `sudo -u xsup`, which prompts for a password unless sudoers allows
  it. Added `setup/steps/configure_xsup_sudoers.sh`, which restores the upstream MagAO-X rule
  `%magaox-dev ALL = (xsup) NOPASSWD: ALL` in `/etc/sudoers.d/xsup`. Passwordless sudo applies
  only to running commands as xsup, not as root. The step was dropped when the setup scripts
  moved to the magao-x-setup repo. The rule was checked with `visudo -cf` but not installed
  here. `xctrl` itself is unchanged: making it non-interactive (`sudo -n`) would turn the
  prompt into a failure on hosts without the rule. The user must run it once on exao0, and be in
  `magaox-dev`.
