import itertools
import json
import numpy as np
from dataclasses import dataclass

import openpilot.common.transformations.orientation as orient
from openpilot.system.hardware import NPILOT

## -- hardcoded hardware params --
@dataclass(frozen=True)
class CameraConfig:
  width: int
  height: int
  focal_length: float

  @property
  def size(self):
    return (self.width, self.height)

  @property
  def intrinsics(self):
    # aka 'K' aka camera_frame_from_view_frame
    return np.array([
      [self.focal_length,  0.0, float(self.width)/2],
      [0.0, self.focal_length, float(self.height)/2],
      [0.0,  0.0, 1.0]
    ])

  @property
  def intrinsics_inv(self):
    # aka 'K_inv' aka view_frame_from_camera_frame
    return np.linalg.inv(self.intrinsics)

@dataclass(frozen=True)
class _NoneCameraConfig(CameraConfig):
  width: int = 0
  height: int = 0
  focal_length: float = 0

@dataclass(frozen=True)
class DeviceCameraConfig:
  fcam: CameraConfig
  dcam: CameraConfig
  ecam: CameraConfig

  def all_cams(self):
    for cam in ['fcam', 'dcam', 'ecam']:
      if not isinstance(getattr(self, cam), _NoneCameraConfig):
        yield cam, getattr(self, cam)

_ar_ox_fisheye = CameraConfig(1928, 1208, 567.0)  # focal length probably wrong? magnification is not consistent across frame
_os_fisheye = CameraConfig(2688 // 2, 1520 // 2, 567.0 / 4 * 3)
_ar_ox_config = DeviceCameraConfig(CameraConfig(1928, 1208, 2648.0), _ar_ox_fisheye, _ar_ox_fisheye)
_os_config = DeviceCameraConfig(CameraConfig(2688 // 2, 1520 // 2, 1522.0 * 3 / 4), _os_fisheye, _os_fisheye)
_neo_config = DeviceCameraConfig(CameraConfig(1164, 874, 910.0), CameraConfig(816, 612, 650.0), _NoneCameraConfig())

DEVICE_CAMERAS = {
  # A "device camera" is defined by a device type and sensor

  # sensor type was never set on eon/neo/two
  ("neo", "unknown"): _neo_config,
  # unknown here is AR0231, field was added with OX03C10 support
  ("tici", "unknown"): _ar_ox_config,

  # before deviceState.deviceType was set, assume tici AR config
  ("unknown", "ar0231"): _ar_ox_config,
  ("unknown", "ox03c10"): _ar_ox_config,

  # simulator (emulates a tici)
  ("pc", "unknown"): _ar_ox_config,
}
prods = itertools.product(('tici', 'tizi', 'mici'), (('ar0231', _ar_ox_config), ('ox03c10', _ar_ox_config), ('os04c10', _os_config)))
DEVICE_CAMERAS.update({(d, c[0]): c[1] for d, c in prods})


@dataclass(frozen=True)
class _CenteredCameraConfig(CameraConfig):
  # a camera whose principal point is not the image center
  cx: float = 0.
  cy: float = 0.

  @property
  def intrinsics(self):
    return np.array([
      [self.focal_length, 0.0, self.cx],
      [0.0, self.focal_length, self.cy],
      [0.0, 0.0, 1.0]
    ])


# nPilotOS wide road camera (S20 ultra-wide, NV12 1920x1440). Not its own optics: the intrinsics that make
# modeld's wide input show what the comma 3 wide camera shows through openpilot's 567 px, (964, 604) model (the
# model learned the comma wide camera as it is, no lens correction). The comma 3 wide optics, measured against its
# road camera (2648 px, (964, 604)) on 2,113 matched points of 24 frame pairs (0000083c, 2026-10-27), within 23 deg
# of its axis (the road camera's field): a pinhole fits (1.1 px median; an equidistant fisheye 1.5 px), 608 px at
# (973.6, 598.7), rotation vector 1.32 / -0.48 / -0.38 deg from the road camera; the horizontal image motion in
# turns gives 626 px (wide / road 0.236). So openpilot shows the comma wide image magnified about 1.07-1.10. The S20
# ultra-wide against its main camera (1905 px, centred): 769.3 px at (961.3, 722.3) (2026-11-08 edge fit), 760.5 px
# from the motion in turns. The least-squares intrinsics that put each device-frame ray (+-30 deg across, -15..20 deg
# up/down) where the comma 3 pipeline puts it: 712-718 px at (956, 747-750), 1.8-2.6 px RMS (689 px with the
# motion ratios); used 716 px at (956, 749). Replayed (2026-11-28/29, ch3 model, 6 S20 segments): the model's own
# wide-from-device estimate moves from pitch +0.5..+0.7 / yaw -1.0..-1.4 deg to +1.25..+1.40 / -0.3..-0.8 deg,
# against +1.18..+1.30 / -0.15..+0.17 for the comma 3's frames fed the same way; redrawing the S20 frame with the
# comma lens curve instead (none, measured, stereographic, equidistant) gave the same within 0.1 deg; curve
# curvature within 1% in all. Before: 785 px at (974, 738), a 2026-10-27 fit of the warped wide images of the two
# devices (NCC 0.32), which the measurements on each device above do not reproduce.
_NPILOT_WIDE = _CenteredCameraConfig(1920, 1440, 716.0, 956.0, 749.0)

# The S20 HAL's 1920x1440 output has a narrower field than android.lens.intrinsicCalibration gives (fx 3000
# at 4032 -> 1428.6 px at 1920), although the HAL reports the whole active array as its crop region (setting
# it, or the preview template, does not change the field; 2026-10-27). Measured against
# a comma 3 driving next to it (SM-G986N, 2026-10-27): the same rotations shift the S20 main image 0.727x as
# far as the comma road image (2648 px), about 1925 px, and matching the warped images gives 1886 px. Replaying
# the drive with 4/3 (1905 px), the model's speed is 1.02-1.04x the CAN speed (0.80-0.82x with 1428.6 px; the
# comma 3's own model 1.00-1.02x).
NPILOT_ROAD_FOCAL_SCALE = 4 / 3

# The comma 4's road camera sits at the device centre (the comma 3's sat about 3 cm right of it), so on a centred
# mount the model sees the road from the car's centre line. The S20 main camera sits next to its ultra-wide, about
# 3 cm left of the phone's centre. modeld warps both model inputs (main camera and ultra-wide) as seen from that comma 4
# position for points on the road and the distance (common/transformations/model.py get_road_shift).
# nTune cameraOffset (common.json) is the S20 main camera's distance left of the car's centre line in cm; 0 is no
# shift. modeld and the UI take a new value during the drive.
COMMA_ROAD_CAMERA_RIGHT = 0.0  # metres, comma 4


def npilot_road_camera_shift(camera_left_cm: float) -> tuple[float, float, float]:
  """Device frame (x forward, y right, z down) move, in metres, from the S20 main camera to the comma 4's."""
  return (0.0, COMMA_ROAD_CAMERA_RIGHT + camera_left_cm / 100.0, 0.0)


def _npilot_config() -> DeviceCameraConfig:
  # nPilotOS (Galaxy S20): main camera and ultra-wide, NV12 1920x1440 (selfdrive/modeld/runners/artifacts.py
  # NPILOT_CAMERA). Without the ROM wide bridge modeld feeds the road frame to its wide input with fcam.
  # camerad writes the main camera's focal length in pixels at 1920 width (the bridge's value scaled by
  # NPILOT_ROAD_FOCAL_SCALE); fallback: SM-G986N android.lens.intrinsicCalibration fx 3000 at 4032, scaled.
  try:
    with open(NPILOT_CAMERA_PATH) as f:
      focal_length = float(json.load(f)['road_focal_length'])
  except (OSError, ValueError, KeyError, TypeError):
    focal_length = 3000.0 * 1920 / 4032 * NPILOT_ROAD_FOCAL_SCALE
  return DeviceCameraConfig(CameraConfig(1920, 1440, focal_length), _NoneCameraConfig(), _NPILOT_WIDE)


NPILOT_CAMERA_PATH = '/data/npilot_camera.json'
if NPILOT:
  # nPilotOS publishes deviceType pc (HardwarePC) and sensor unknown
  DEVICE_CAMERAS[("pc", "unknown")] = _npilot_config()

# device/mesh : x->forward, y-> right, z->down
# view : x->right, y->down, z->forward
device_frame_from_view_frame = np.array([
  [ 0.,  0.,  1.],
  [ 1.,  0.,  0.],
  [ 0.,  1.,  0.]
])
view_frame_from_device_frame = device_frame_from_view_frame.T


# aka 'extrinsic_matrix'
# road : x->forward, y -> left, z->up
def get_view_frame_from_road_frame(roll, pitch, yaw, height):
  device_from_road = orient.rot_from_euler([roll, pitch, yaw]).dot(np.diag([1, -1, -1]))
  view_from_road = view_frame_from_device_frame.dot(device_from_road)
  return np.hstack((view_from_road, [[0], [height], [0]]))



# aka 'extrinsic_matrix'
def get_view_frame_from_calib_frame(roll, pitch, yaw, height):
  device_from_calib= orient.rot_from_euler([roll, pitch, yaw])
  view_from_calib = view_frame_from_device_frame.dot(device_from_calib)
  return np.hstack((view_from_calib, [[0], [height], [0]]))


def vp_from_ke(m):
  """
  Computes the vanishing point from the product of the intrinsic and extrinsic
  matrices C = KE.

  The vanishing point is defined as lim x->infinity C (x, 0, 0, 1).T
  """
  return (m[0, 0]/m[2, 0], m[1, 0]/m[2, 0])


def roll_from_ke(m):
  # note: different from calibration.h/RollAnglefromKE: i think that one's just wrong
  return np.arctan2(-(m[1, 0] - m[1, 1] * m[2, 0] / m[2, 1]),
                    -(m[0, 0] - m[0, 1] * m[2, 0] / m[2, 1]))


def normalize(img_pts, intrinsics):
  # normalizes image coordinates
  # accepts single pt or array of pts
  intrinsics_inv = np.linalg.inv(intrinsics)
  img_pts = np.array(img_pts)
  input_shape = img_pts.shape
  img_pts = np.atleast_2d(img_pts)
  img_pts = np.hstack((img_pts, np.ones((img_pts.shape[0], 1))))
  img_pts_normalized = img_pts.dot(intrinsics_inv.T)
  img_pts_normalized[(img_pts < 0).any(axis=1)] = np.nan
  return img_pts_normalized[:, :2].reshape(input_shape)


def denormalize(img_pts, intrinsics, width=np.inf, height=np.inf):
  # denormalizes image coordinates
  # accepts single pt or array of pts
  img_pts = np.array(img_pts)
  input_shape = img_pts.shape
  img_pts = np.atleast_2d(img_pts)
  img_pts = np.hstack((img_pts, np.ones((img_pts.shape[0], 1), dtype=img_pts.dtype)))
  img_pts_denormalized = img_pts.dot(intrinsics.T)
  if np.isfinite(width):
    img_pts_denormalized[img_pts_denormalized[:, 0] > width] = np.nan
    img_pts_denormalized[img_pts_denormalized[:, 0] < 0] = np.nan
  if np.isfinite(height):
    img_pts_denormalized[img_pts_denormalized[:, 1] > height] = np.nan
    img_pts_denormalized[img_pts_denormalized[:, 1] < 0] = np.nan
  return img_pts_denormalized[:, :2].reshape(input_shape)


def get_calib_from_vp(vp, intrinsics):
  vp_norm = normalize(vp, intrinsics)
  yaw_calib = np.arctan(vp_norm[0])
  pitch_calib = -np.arctan(vp_norm[1]*np.cos(yaw_calib))
  roll_calib = 0
  return roll_calib, pitch_calib, yaw_calib


def device_from_ecef(pos_ecef, orientation_ecef, pt_ecef):
  # device from ecef frame
  # device frame is x -> forward, y-> right, z -> down
  # accepts single pt or array of pts
  input_shape = pt_ecef.shape
  pt_ecef = np.atleast_2d(pt_ecef)
  ecef_from_device_rot = orient.rotations_from_quats(orientation_ecef)
  device_from_ecef_rot = ecef_from_device_rot.T
  pt_ecef_rel = pt_ecef - pos_ecef
  pt_device = np.einsum('jk,ik->ij', device_from_ecef_rot, pt_ecef_rel)
  return pt_device.reshape(input_shape)


def img_from_device(pt_device):
  # img coordinates from pts in device frame
  # first transforms to view frame, then to img coords
  # accepts single pt or array of pts
  input_shape = pt_device.shape
  pt_device = np.atleast_2d(pt_device)
  pt_view = np.einsum('jk,ik->ij', view_frame_from_device_frame, pt_device)

  # This function should never return negative depths
  pt_view[pt_view[:, 2] < 0] = np.nan

  pt_img = pt_view/pt_view[:, 2:3]
  return pt_img.reshape(input_shape)[:, :2]

