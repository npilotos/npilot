"""Validate one consistent set of model, runtime and compiled GPU artifacts."""
from contextlib import contextmanager
import fcntl
import hashlib
import json

from openpilot.selfdrive.modeld.runners.tinygrad_setup import MODELS_DIR, RUNTIME_ROOT, uses_ir3
from openpilot.system.hardware import NPILOT

# nPilotOS: the S20 cameras are published as NV12 1920x1440 (4:3; narrower than the sensor's full field, see
# common/transformations/camera.py NPILOT_ROAD_FOCAL_SCALE) in the camera's
# own buffers: gralloc rows of 2048 bytes, the UV plane after 1536 rows (npilot-camera reports the layout and
# modeld checks it). See common/transformations/camera.py for the intrinsics.
# blur_kernel: the warp blurs the luma with this separable 1-D kernel, see selfdrive/modeld/npilot_image.py
# road_shift: the transforms carry a road camera shift (common/transformations/model.py get_road_shift)
NPILOT_CAMERA = {'width': 1920, 'height': 1440, 'stride': 2048, 'y_height': 1536, 'uv_height': 720,
                 'blur_kernel': [11, 39, 147, 39, 11], 'road_shift': True}

ARTIFACT_NAMES = ('driving_tinygrad.pkl', 'driving_warp_tinygrad.pkl',
                  'dmonitoring_model_tinygrad.pkl', 'dm_warp_tinygrad.pkl')


def built_artifacts():
  return ARTIFACT_NAMES[:2] if uses_ir3() else ARTIFACT_NAMES


def sha256(path):
  with path.open('rb') as file:
    return hashlib.file_digest(file, 'sha256').hexdigest()


def runtime_hash():
  digest = hashlib.sha256()
  for path in sorted(RUNTIME_ROOT.rglob('*.py')):
    digest.update(path.relative_to(RUNTIME_ROOT).as_posix().encode())
    digest.update(path.read_bytes())
  return digest.hexdigest()


@contextmanager
def artifact_lock(exclusive=False):
  with (MODELS_DIR / '.compile.lock').open('a+b') as lock:
    fcntl.flock(lock, fcntl.LOCK_EX if exclusive else fcntl.LOCK_SH)
    try:
      yield
    finally:
      fcntl.flock(lock, fcntl.LOCK_UN)


def load_manifest():
  manifest = json.loads((MODELS_DIR / 'model_manifest.json').read_text())
  if NPILOT:
    manifest['camera'] = NPILOT_CAMERA
  return manifest


def validate_artifacts(device):
  manifest = load_manifest()
  build = json.loads((MODELS_DIR / 'driving_build.json').read_text())
  expected = dict(models=manifest['models'], tinygrad_commit=manifest['tinygrad_commit'],
                  device=device, camera=manifest['camera'], runtime_sha256=runtime_hash())
  if any(build.get(key) != value for key, value in expected.items()):
    raise ValueError('Rebuild models for this model, runtime, camera and device')
  for name in built_artifacts():
    if build.get('artifacts', {}).get(name) != sha256(MODELS_DIR / name):
      raise ValueError(f'Incomplete or stale model artifact: {name}')
  return manifest
