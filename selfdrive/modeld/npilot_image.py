"""nPilotOS (Galaxy S20): the camera image brought closer to the comma 3's for the driving model.

Measured against a comma 3 driving next to the S20 (SM-G986N, 2026-10-27, same model): the S20's model input
is brighter and more contrasty (mean 110-137 vs 82-103), about twice as sharp, has twice the chroma spread, and
at low speed more frame-to-frame noise. Replaying the S20's lossless recording of that drive through the model
with the processing below (this GPU form; it matches the same processing done with ffmpeg within a few %), the
95 % intervals of the S20/comma 3 path jitter ratios include 1 at every speed band up to 15 m/s and at 10, 20
and 40 m; with the focal lengths alone, 0-3 m/s at 10 m was 1.36 [1.09-1.70]. The model's own path uncertainty
stays higher than the comma 3's in slow turns at intersections.

  Y:  blur (in the warp: runners/artifacts.py NPILOT_CAMERA blur_kernel), the 1-D kernel ffmpeg gblur=sigma=1 uses
      ([1, 3, 11, 39, 147, 39, 11, 3, 1] / 255, measured; the middle 5 taps, 97 %), applied in both directions
      -> temporal denoise (ffmpeg hqdn3d, temporal strength TEMPORAL_STRENGTH) -> brightness curve (main / wide)
      -> OUTPUT_GAMMA
  UV: temporal denoise -> chroma spread scaled by CHROMA_SCALE

At night the camera bridge lowers the S20's exposure (down to -1.5 EV) and turns its noise reduction off; the
brightness curve and the temporal denoise strength here follow the same `night` (NIGHT_* below).

The warp samples the camera frame at fixed pixels for a given calibration, so filtering its output per pixel
over time is the same as filtering the camera frame before the warp.
"""
import math

import numpy as np
from tinygrad import Tensor, TinyJit, dtypes

TEMPORAL_STRENGTH = 8.0  # hqdn3d luma_tmp / chroma_tmp: a difference this large keeps 25 % of the previous value
# 0.5 matched the comma 3's chroma spread (the S20's is about twice it). Replayed through the model on the PC (2026-11-04,
# S20 00000050 dusk and 00000059 day, 10 s block bootstrap, against 0.5): 0.75 heading error 1 s 0.988 [0.97-0.99]
# (dusk), path yStd 0.987 / 0.989 (dusk / day); 1.0 went the same way a little further (0.980, 0.983 / 0.989) with
# the lane line probability lower (down to 0.95 x where few lines show, 0.97 x with 0.75). Both drives mostly steered by
# the S20, which favours 0.5.
CHROMA_SCALE = 0.75
# S20 luma -> comma 3 luma: the histogram match of the two devices' model inputs, fitted with a cubic. With the
# camera bridge's day setting (noise reduction off, compensation 0), a daylight road scene shot side by side
# (2026-10-28, 10 frames each): largest deviation 7.4 between 5 and 250, both cameras (ultra-wide against the comma
# wide camera). The earlier fit (noise reduction on, 5 / 8 scenes) came out up to 29 darker on this scene.
BRIGHTNESS_CUBIC = (5.933453970293967e-06, 0.000672224910825478, 0.228799955549918, 45.91287497422442)
BRIGHTNESS_CUBIC_WIDE = (1.2886869527569798e-05, -0.0029833622352881824, 0.7490861337777045, 29.22145395155621)
# At night (the camera bridge's `night` 1: exposure compensation -1.5 EV, noise reduction off) the S20 / comma 3 match
# of a night scene shot side by side (2026-10-27, window scene, 10 frames each; largest deviation 7.2). Between day
# and night the brightness table and the temporal denoise strength go linearly with `night` (no step): the comma 3
# keeps its night frames dark and noisy, the S20 with its own processing bright and smooth.
NIGHT_BRIGHTNESS_CUBIC = (1.0630026845912222e-05, -0.001722735175902892, 0.45428547990857376, 22.441682772379618)
NIGHT_BRIGHTNESS_CUBIC_WIDE = (8.272651683590265e-06, -0.0015730981501536263, 0.45090814417604663, 23.2103471970862)
NIGHT_TEMPORAL_STRENGTH = 0.0  # the S20 at night has less frame-to-frame noise than the comma 3 even unfiltered
# After the brightness table, day and night: luma 255 x (y / 255) ** OUTPUT_GAMMA, a little darker in the mid tones.
# Replayed through the model on the PC (2026-11-01, S20 0000000f rainy night and 00000026 day, the frames the S20 was
# not steering on, 10 s block bootstrap): heading error 2 s ahead 0.967 [0.95-0.99] (night) and 0.952 [0.93-0.98]
# (day) of the table alone, path yStd 0.976 / 0.986; brighter (0.8, or +10) came out worse on both. Not in the
# camera bridge's exposure target (it inverts the cubics above only), so the exposure stays as it was.
OUTPUT_GAMMA = 1.25

def temporal_gamma(strength: float) -> float:
  """hqdn3d's temporal weight of the previous value: (1 - |d| / 255) ** gamma."""
  return math.log(0.25) / math.log(1.0 - min(strength, 252.0) / 255.0 - 0.00001)


def brightness_table(cubic=BRIGHTNESS_CUBIC) -> np.ndarray:
  x = np.arange(256, dtype=np.float64)
  return np.clip(np.polyval(cubic, x) + 0.5, 0, 255).astype(np.uint8)


def night_tables(day, night):
  levels = np.arange(101, dtype=np.float32)[:, None] / 100
  d, n = (brightness_table(curve).astype(np.float32) for curve in (day, night))
  tables = np.clip(np.round(d + levels * (n - d)), 0, 255)
  return np.clip(np.round(255 * (tables / 255) ** OUTPUT_GAMMA), 0, 255).astype(np.uint8)


class ImageFilter:
  """Applied to the warped model input (uint8, frames x 6 x H x W: 4 luma, U, V channels; frame 0 the main camera,
  frame 1 the ultra-wide); keeps the denoised values between frames on the GPU. Each call takes how dark each
  camera's scene is (`night`, 0 day .. 1 night, from the camera bridge)."""
  def __init__(self, shape, device):
    from openpilot.selfdrive.modeld.runners.frame_jit import FrameJit
    assert shape[0] == 2, 'main and wide frames'
    self.device = device
    self.prev = Tensor.zeros(shape, dtype=dtypes.float32, device=device).contiguous().realize()
    self.main_tables = night_tables(BRIGHTNESS_CUBIC, NIGHT_BRIGHTNESS_CUBIC)
    self.wide_tables = night_tables(BRIGHTNESS_CUBIC_WIDE, NIGHT_BRIGHTNESS_CUBIC_WIDE)
    self.gammas = np.array([temporal_gamma(TEMPORAL_STRENGTH + i / 100 * (NIGHT_TEMPORAL_STRENGTH - TEMPORAL_STRENGTH))
                            for i in range(101)], dtype=np.float32)
    self.table_offset = Tensor(np.array([0, 256], dtype=np.int32).reshape(2, 1, 1, 1), device=device).realize()
    # per call: one 256-entry table per frame (indexed by luma + 256 * frame) and each frame's temporal gamma
    self.table = Tensor.zeros(512, dtype=dtypes.uint8, device=device).contiguous().realize()
    self.gamma = Tensor.zeros(2, 1, 1, 1, dtype=dtypes.float32, device=device).contiguous().realize()
    self.run = FrameJit(TinyJit(self._run), {0: shape})
    self.fresh = True
    self.last_night = None

  def set_night(self, night):
    # Preserve rounding to two decimal places before converting to a table index.
    levels = tuple(round(round(min(1., max(0., float(n))), 2) * 100) for n in night)
    if levels == self.last_night: return
    # Replay tools can replace the table before the first frame. Bind the same buffers the filter captures.
    if self.last_night is None:
      self.table_buffer = self.table._buffer()
      self.gamma_buffer = self.gamma._buffer()
    main, wide = levels
    table = self.table_buffer.as_memoryview(allow_zero_copy=True)
    table[:256] = self.main_tables[main]
    table[256:] = self.wide_tables[wide]
    self.gamma_buffer.as_memoryview(allow_zero_copy=True)[:] = self.gammas[[main, wide]].tobytes()
    self.last_night = levels

  def _run(self, img: Tensor) -> Tensor:
    cur = img.cast(dtypes.float32)
    d = self.prev - cur
    w = (1.0 - d.abs() / 255.0).maximum(0.0).pow(self.gamma)
    # its own buffer first: the output and the carried-over values both read it, so the update of prev
    # cannot run before the output is computed from the old prev (it did in the jit)
    den = (cur + d * w).contiguous().realize()
    q = den.round().clip(0, 255)
    y = self.table[q[:, :4].cast(dtypes.int32) + self.table_offset]
    uv = ((q[:, 4:] - 128.0) * CHROMA_SCALE + 128.0).round().clip(0, 255).cast(dtypes.uint8)
    out = y.cat(uv, dim=1).contiguous().realize()
    self.prev.assign(den).realize()
    return out

  def __call__(self, img: Tensor, night=(0.0, 0.0)) -> Tensor:
    self.set_night(night)
    return self.apply(img)

  def apply(self, img: Tensor) -> Tensor:
    if self.fresh:
      # hqdn3d starts from the first frame itself
      self.prev.assign(img.cast(dtypes.float32)).realize()
      self.fresh = False
    return self.run(img)

  def reset(self):
    self.fresh = True
    self.run.clear()
