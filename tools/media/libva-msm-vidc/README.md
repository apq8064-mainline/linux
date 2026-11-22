# VA-API backend for the APQ8064 VIDC decoder

`msm_drv_video.so` lets VA-API applications (Firefox, Chromium, mpv, VLC,
ffmpeg, GStreamer's `va` plugins) use the H.264 decoder of the `msm8960-vidc`
driver (`drivers/media/platform/qcom/msm8960-vidc.c`) without knowing about
V4L2.

## How it is found

libva opens the DRM render node and loads `<driver name>_drv_video.so`. The
DRM driver of every Qualcomm Adreno SoC is `msm`, so the backend is installed
as `msm_drv_video.so` and needs no configuration. It ignores the DRM file
descriptor and finds the V4L2 node named `msm8960-vidc-decoder`. If that node
does not exist, initialisation fails and applications fall back to software,
so the file is only meant to be packaged for APQ8064 devices.

## How it works

* VA-API passes parsed parameters, not SPS/PPS NAL units, but the firmware
  needs a real Annex-B stream. For every picture the backend synthesises the
  SPS and PPS from the VA parameters (`src/h264_headers.c`) and appends each
  slice NAL as `00 00 01` plus the slice data buffer, which is the complete NAL
  including its header byte.
* A VA surface is a V4L2 CAPTURE buffer. `vaExportSurfaceHandle` returns its
  DMA-BUF as `DRM_PRIME_2` (NV12, linear), so applications can import it without
  a copy.
* The firmware keeps its own reference pictures, so the reference lists in the
  VA parameters are ignored. The backend sets
  `V4L2_CID_MSM8960_VIDC_DECODE_ORDER`, so every input returns the picture it
  has just decoded in the surface the application chose, and the application
  does the reordering.

## Limits

* H.264 constrained baseline, main and high profile, progressive 4:2:0 8-bit,
  up to 1920x1088.
* One decode session at a time. A second one fails and the application falls
  back to software.
* Interlaced streams, scaling matrices, non-4:2:0 and high bit depth are
  rejected.

## Debugging

`MSM_VIDC_VA_DEBUG=1` logs backend calls to stderr, `MSM_VIDC_VA_DEBUG=2`
also prints one line per decoded picture.

`tests/va_probe.py` initialises libva on the render node and lists the
profiles and entry points the backend reports.

## Firefox

Firefox needs `media.ffmpeg.vaapi.enabled`,
`media.ffmpeg.vaapi.force-surface-zero-copy` and
`media.ffmpeg.disable-software-fallback`. Without the last one it abandons
VA-API after a second, because 1080p30 decoding takes about as long as the
frame duration.
