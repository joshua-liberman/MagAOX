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
- The connection loss originates outside the app (USB link, host USB configuration, cabling, or
  another process using DCAM). Nothing in `hamCtrl` was found that would drop the link. The
  software fix is recovery, not prevention.
- The plan says the stream fails "within a few seconds"; the user reported about 5 minutes.
  The fix does not depend on the interval.
- On reconnect, the user's last runtime settings should take precedence over the config file.
- Turning `streaming.toggle` Off while a reconnect is pending cancels the automatic resume.

## Requirements
- R1: Identify the source of the stream failure. Done: `DCAMERR.NOCONNECTION`; the physical
  cause still needs host-side diagnosis (see Follow-up).
- R2: A lost camera link must not kill the stream permanently. Done: automatic close, reopen,
  settings restore, and stream resume.
- R3: Other unrequested capture exits must restart the stream. Done, with a cap of
  `MAX_STREAM_RESTARTS`.
- R4: Dropped frames should not kill the stream. **Proposed, not implemented**:
  `wait_capevent_frameready` errors `LOSTFRAME` (0x80000301) and `MISSINGFRAME_TROUBLE`
  (0x80000F06) would be logged and counted while capture continues. Today they go through the
  restart path, which causes a short gap.
- R5: Continuous streaming while On. Met except during an actual link loss. Recovery leaves a
  gap of at least one `loop()` period (1 s) plus camera reopen time.
- R6: Add a test that the camera can run uninterrupted. **Proposed, not implemented**:
  `apps/hamCtrl/test/test_hamCtrl.py`, following `apps/aoSim/test/test_aoSim.py`, with a
  fake DCAM that covers:
  - steady streaming;
  - `NOCONNECTION` then reconnect with settings restored and streaming resumed;
  - an unexpected stop restarting the stream;
  - a lost camera detected while idle;
  - dropped frames tolerated (once R4 is in).
  A hardware soak test (stream for N minutes on `camfire` and check that the shmim
  frame counter advances) would be a manual procedure documented here.

## Questions and Points of Clarification
1. R4 (dropped frames): should `LOSTFRAME` / `MISSINGFRAME_TROUBLE` be tolerated with a
   counter, published to INDI and logged at a rate limit, rather than restarting capture?
2. R6 (test): is the pytest layout `apps/hamCtrl/test/test_hamCtrl.py` with a fake DCAM
   acceptable? It needs numpy, purepyindi2, xconf and magaox importable, so it would run on
   the instrument or in the container, not in a bare environment.
3. R5: is a few-second gap during an actual USB disconnect acceptable? Removing it requires
   fixing the link itself, not the app.
4. Rule #12 branch naming: the git user is `joshua-liberman` but the local username and the
   existing branch are `jliberman`. I used the existing `jliberman/orcafire-framedrop`.
5. Rule #8 asks for `clang-format`, which does not apply to Python, and `hamCtrl` has no Python
   formatter configured. No formatter was run.

## Follow-up and Edge Cases
- Host-side diagnosis of the link loss (on the camera host, around a failure timestamp):
  - `dmesg -T` for USB disconnect or reset messages;
  - `/sys/module/usbcore/parameters/usbfs_memory_mb` (Linux default 16 is low for USB3
    cameras);
  - USB autosuspend settings;
  - a direct host port instead of a hub, and a different cable;
  - whether a second `hamCtrl` instance runs on the same host. Its repeated
    `Dcamapi.init()`/`uninit()` retries in `_init_camera()` could disturb the streaming
    camera.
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
