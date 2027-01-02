"""Current official driver model and luma warp on the comma 3 GPU."""
import base64
import pickle
import numpy as np

from openpilot.selfdrive.modeld.runners.tinygrad_setup import MODELS_DIR
from tinygrad import Device, Tensor
from tinygrad.engine.realize import lower_and_compile
from examples.openpilot.helpers import load_pickle
from openpilot.selfdrive.modeld.runners.artifacts import artifact_lock, validate_artifacts


class DriverModel:
  def __init__(self):
    with artifact_lock():
      manifest = validate_artifacts(Device.DEFAULT)
      self.camera = manifest['camera']
      artifact = load_pickle(MODELS_DIR / 'dmonitoring_model_tinygrad.pkl', out_of_band=True)
      if artifact['input_specs']['input_img'][2] != Device.DEFAULT:
        raise ValueError('Driver artifact targets a different GPU')
      self.output_slices = pickle.loads(base64.b64decode(artifact['metadata']['metadata']['output_slices']))
      self.calib = np.zeros(artifact['input_specs']['calib'][0], dtype=np.float32)
      self.calib_host = Tensor(self.calib, device='NPY')._buffer()
      self.calib_device = Tensor(self.calib, device=Device.DEFAULT).realize()
      with (MODELS_DIR / 'dm_warp_tinygrad.pkl').open('rb') as file:
        warp = pickle.load(file)
      self.frame = np.zeros(warp['input_specs']['input_frame'][0], dtype=np.uint8)
      self.frame_host = Tensor(self.frame, device='NPY')._buffer()
      self.frame_device = Tensor(self.frame, device=Device.DEFAULT).realize()
      self.transform = np.zeros((3, 3), dtype=np.float32)
      self.transform_host = Tensor(self.transform, device='NPY').realize()
      self.run_warp = warp['run']
      self.run_warp.captured._linear = lower_and_compile(self.run_warp.captured._linear)
      self.run_model = artifact['run']
      self.run_model.captured._linear = lower_and_compile(self.run_model.captured._linear)
      self.outputs = {name: Tensor(np.zeros(shape, dtype=dtype), device=device).realize()
                      for name, (shape, dtype, device) in artifact['output_specs'].items()}

  def validate_camera(self, client):
    expected = (self.camera['width'], self.camera['height'], self.camera['stride'],
                self.camera['stride'] * self.camera['y_height'])
    actual = (client.width, client.height, client.stride, client.uv_offset)
    if actual != expected:
      raise ValueError(f'Driver camera layout {actual} does not match compiled layout {expected}')

  def run(self, frame, calib, transform):
    if frame.dtype != np.uint8 or frame.size < self.frame.size:
      raise ValueError('Invalid driver camera frame')
    np.copyto(self.frame, frame[:self.frame.size])
    self.calib[0] = calib
    self.transform[:] = transform
    self.calib_device._buffer().copy_from(self.calib_host)
    self.frame_device._buffer().copy_from(self.frame_host)
    image = self.run_warp(input_frame=self.frame_device, M_inv=self.transform_host)
    self.run_model(output_buffers=self.outputs, input_img=image, calib=self.calib_device)
    raw = self.outputs['outputs'].numpy().astype(np.float32).reshape(-1)
    if not np.isfinite(raw).all():
      raise RuntimeError('Driver model returned non-finite output')
    return raw

  def warmup(self):
    self.run(self.frame, np.zeros(3, dtype=np.float32), np.eye(3, dtype=np.float32))
