# Hamamatsu Camera Control

Python MagAO-X app for controlling Hamamatsu qCMOS / ORCA cameras via DCAM.
Requires the Hamamatsu DCAM SDK and DCAM-API Lite for Linux.

## Install

```bash
cd /opt/MagAOX/source/MagAOX/apps/hamCtrl
make install
```

This uses the standard MagAO-X Python app Makefile (`Make/pythonApp.mk`) and installs
the `xapp.hamCtrl` package plus a `/opt/MagAOX/bin/hamCtrl` symlink.

## Config

| Field | Purpose |
| --- | --- |
| `camera_id` | Substring matched against DCAM `CAMERAID` or `BUS` (e.g. `"000027"`, `"S/N: 000027"`, or a USB path). Required when more than one Hamamatsu camera is connected. |
| `shmim_name` | ImageStream name. Defaults to the INDI device name (`-n`) when empty. |
| `data_dir` | Raw image directory for saving the camera stream. Defaults to `/opt/MagAOX/rawimages/<device>` when empty. |
| `exptime`, `binning`, `hpos`, `vpos`, `hsize`, `vsize`, `defectCorrect_Mode` | read bounds and update indi after the selected camera is opened. |

## Frame rate

`frame_rate.current` is read-only INDI, with min/max from DCAM `INTERNALFRAMERATE`
(`prop_getattr` valuemin/valuemax). Bounds refresh after open and whenever ROI size
(`hsize`/`vsize`), binning, or exposure time changes.

depends on exposure time + ROI/readout. Backend `set_frame_rate()` remains for cameras where DCAM
marks the property writable, but no INDI `target` is published.

## Working Controls
_List of controls via cursesINDI interface and there rough estimated status._

| INDI Prop | Short Name | Description | Value Type | Units | Range |  Working Status | 
| ------------- | ------ | ----------- | ------------ | ------ | ------------ | -------- |
| exptime | Exposure Time | Controls setting and viewing Exposure Time. | float | sec | 0.000033949 - 1800.000015185, step = 0.00000001 |Working | 
| hpos | Horizontal Position | ROI horizontal position (~x center pixel of window).  | float | - | 0-4092, step=4 | Working | 
| vpos | Vertical Position | ROI vertical position (~y center pixel of window).  | float | - | 0-2300, step=4 | Working | 
| hsize | Horizontal Size | The 'width' for the ROI | float | - | 4-4096, step=4 | Working |
| vsize | Vertical Size | The 'height' for the ROI | float | - | 4-2304, step=4 | Working |
| binning | Binning | Sets the binning. A higher range is potential but this feature has been 'picky' sometimes. | float | - | 1.0 = 1x1, 2.0 = 2x2, 4.0 = 4x4 | Partly? |
| gain | Contrast Gain | Set the contrast gain | float | - | - | Not Working |
| temp | Temperature | Current temperature of the sensor. | float | C | -50-100 | Working | 
 
_Range values are assuming Dcam is set to `SENSORMODE_AREA`. Refer to the HTML docs for the 15550-22UP property information for more details._

## Acquisition statistics and recovery

`acq_stats` is read-only INDI, updated every `loop()` pass. Counts reset at each stream start, except `reconnects`.

| Element | Meaning |
| --- | --- |
| `frames` | Frames published to the shmim |
| `dropped` | Frames transferred but replaced by a newer one before publishing. hamCtrl publishes only the newest frame, so this is expected when the camera outpaces the app, and it is never logged as a warning |
| `skipped` | Camera frames that never reached the host, counted from framestamp gaps. A non-zero value points at the USB link |
| `lost_events` | DCAM `LOSTFRAME` / `MISSINGFRAME_TROUBLE` wait results. Capture continues |
| `stamp_errors` | Framestamp advanced by less than the transfer count |
| `reconnects` | Times the camera was closed and reopened after `NOCONNECTION`, since app start |

New `skipped`, `lost_events` or `stamp_errors` counts are logged as a warning at most every 10 s.

If DCAM reports `NOCONNECTION`, hamCtrl closes the camera and reopens it. It then restores the ROI, exposure, binning, defect correction and bit depth in use at the time of the loss, and resumes streaming if it was on. Any other unexpected end of capture restarts the stream. After 5 restarts in a row with no frames, streaming is turned off.

## Host USB setup

Recovery leaves a gap in the stream, so the USB host must be configured so the link does not fail. The kernel's usbfs buffer limit defaults to 16 MB, smaller than one full ORCA-Fire frame (4432 x 2368 x 2 bytes, about 21 MB). Raise it on any host that runs hamCtrl:

```bash
cat /sys/module/usbcore/parameters/usbfs_memory_mb                      # 16 = kernel default
echo 1000 | sudo tee /sys/module/usbcore/parameters/usbfs_memory_mb     # takes effect now, until reboot
sudo grubby --update-kernel=ALL --args="usbcore.usbfs_memory_mb=1000"   # persistent (EL9; usbcore is built in)
```

Restart hamCtrl after changing it. To check the link while streaming:

- `acq_stats.reconnects` and `acq_stats.skipped` should stay at 0.
- `dmesg -T | grep usb` should show no `reset SuperSpeed USB device` for the camera.

If the stream still fails, stop hamCtrl and run `tools/dcam_soak.py`. It streams with the same DCAM wrapper, without hamCtrl, and reports the exact failing call and time. Run it once bare and once with `--poll-hz 1` (hamCtrl's property reads during capture) to tell host or hardware problems apart from app-triggered ones:

```bash
cd apps/hamCtrl
python3 tools/dcam_soak.py --camera-id 000027 --minutes 30
python3 tools/dcam_soak.py --camera-id 000027 --minutes 30 --poll-hz 1
```

## Related Docs

- [ORCA-Fire C16240-20UP](https://www.hamamatsu.com/us/en/product/cameras/cmos-cameras/C16240-20UP.html)
- [Driver Software (DCAM)](https://www.hamamatsu.com/jp/en/product/cameras/software/driver-software.html)
- [Hamamatsu Listing Overview](https://www.hamamatsu.com/jp/en/product/cameras/qcmos-cameras/C15550-22UP.html)
- [Catalog ORCA-Quest 2 qCMOS Camera](https://www.hamamatsu.com/content/dam/hamamatsu-photonics/sites/documents/99_SALES_LIBRARY/sys/SCAS0166E_C15550-22UP.pdf)
