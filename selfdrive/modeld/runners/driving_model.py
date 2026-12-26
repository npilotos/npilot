"""Native GPU model execution; temporal queues stay in the upstream ONNX graph."""
import base64
import ctypes
import math
import pickle
import time

import numpy as np

from openpilot.selfdrive.modeld.runners.tinygrad_setup import MODELS_DIR, uses_ir3
from tinygrad import Tensor, Device
from tinygrad.dtype import dtypes
from tinygrad.engine.realize import lower_and_compile
from tinygrad.helpers import round_up
from tinygrad.uop.ops import UOp
from examples.openpilot.helpers import load_pickle
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.selfdrive.modeld.npilot_image import ImageFilter
from openpilot.selfdrive.modeld.runners.frame_jit import FrameJit
from openpilot.selfdrive.modeld.parse_model_outputs import Parser
from openpilot.selfdrive.modeld.runners.artifacts import artifact_lock, validate_artifacts
from openpilot.system.hardware import NPILOT


def input_view(buffer, shape, dtype, offset):
  view = buffer.view(math.prod(shape), dtype, offset).ensure_allocated()
  return Tensor(UOp.from_buffer(view)).reshape(shape)


class DrivingModel:
  def __init__(self):
    self.remote = None
    self.remote_active = False
    self.remote_parsed = (None, None)
    with artifact_lock():
      self.load()

  def load(self):
    manifest = validate_artifacts(Device.DEFAULT)
    self.camera = manifest['camera']
    self.frame_copy_size = self.camera['stride'] * (self.camera['y_height'] + self.camera['uv_height'])
    # each camera's transform: the 3x3 warp matrix, with a road shift the rows a and b (compile_warp.py)
    self.transform_rows = 5 if self.camera.get('road_shift') else 3
    artifact = load_pickle(MODELS_DIR / 'driving_tinygrad.pkl', out_of_band=True)
    self.device = artifact['input_specs']['new_img'][2]
    if self.device != Device.DEFAULT:
      raise ValueError('Driving artifact targets a different GPU')
    self.input_shapes = {name: (shape, np.dtype(dtype)) for name, (shape, dtype, _) in artifact['input_specs'].items()}
    self.state_pairs = {name: f'next_{name}' for name in self.input_shapes
                        if f'next_{name}' in artifact['metadata']['output_shapes']}
    if not self.state_pairs:
      raise ValueError('Driving model has no temporal state outputs')
    self.output_slices = pickle.loads(base64.b64decode(artifact['metadata']['metadata']['output_slices']))
    self.prev_desire = np.zeros(ModelConstants.DESIRE_LEN, dtype=np.float32)
    self.pack_inputs()
    with (MODELS_DIR / 'driving_warp_tinygrad.pkl').open('rb') as file:
      warp = pickle.load(file)
    if any(warp['input_specs'][name][0] != (self.frame_copy_size,) for name in ('input_frame_0', 'input_frame_1')):
      raise ValueError('Driving warp does not match camera buffers')
    if warp['input_specs']['M_inv'][0] != (2, self.transform_rows, 3):
      raise ValueError('Driving warp does not match the transforms')
    self.run_warp = warp['run']
    self.run_warp.captured._linear = lower_and_compile(self.run_warp.captured._linear)
    self.run_model = artifact['run']
    self.run_model.captured._linear = lower_and_compile(self.run_model.captured._linear)
    self.outputs = {name: Tensor(np.zeros(shape, dtype=dtype), device=device).realize()
                    for name, (shape, dtype, device) in artifact['output_specs'].items()}
    # Only the temporal outputs swap buffers. Keep reading fresh predictions from the fixed output.
    self.prediction_buffer = self.outputs['outputs']._buffer()
    self.parser = Parser()
    # nPilotOS: the S20 image brought closer to the comma 3's (selfdrive/modeld/npilot_image.py)
    self.image_filter = None
    if NPILOT:
      self.run_warp = FrameJit(self.run_warp, {name: spec[0] for name, spec in warp['input_specs'].items()})
      self.image_filter = ImageFilter(self.input_shapes['new_img'][0], self.device)

  def pack_inputs(self):
    self.input_queues = {name: Tensor(np.zeros(shape, dtype=dtype), device=self.device).realize()
                         for name, (shape, dtype) in self.input_shapes.items() if name in self.state_pairs}
    shapes = {'tfm': (2, self.transform_rows, 3)} | {name: shape for name, (shape, dtype) in self.input_shapes.items()
                                  if name not in self.state_pairs and name != 'new_img'}
    for name in shapes.keys() - {'tfm'}:
      if self.input_shapes[name][1] != np.dtype(np.float32):
        raise ValueError(f'Unsupported host input dtype for {name}')
    host_size = sum(round_up(math.prod(shape) * 4, 128) for shape in shapes.values())
    self.packed_input = np.zeros(host_size + 2 * self.frame_copy_size, dtype=np.uint8)
    self.input_host = Tensor(self.packed_input, device='NPY')._buffer()
    self.input_device = Tensor(self.packed_input, device=self.device)._buffer()
    self.npy = {}
    offset = 0
    for name, shape in shapes.items():
      self.npy[name] = np.ndarray(shape, dtype=np.float32, buffer=self.packed_input, offset=offset)
      self.input_queues[name] = input_view(self.input_device, shape, dtypes.float32, offset)
      offset += round_up(self.npy[name].nbytes, 128)
    self.frames = self.packed_input[host_size:].reshape(2, self.frame_copy_size)
    # the host inputs alone, for runs whose frames the GPU reads in place
    self.input_host_values = memoryview(self.packed_input)[:host_size]
    self.input_device_values = self.input_device.view(host_size, dtypes.uint8, 0).ensure_allocated()
    self.frame_copies = [input_view(self.input_device, (self.frame_copy_size,), dtypes.uint8, host_size + i * self.frame_copy_size)
                         for i in range(2)]
    self.transforms = self.input_queues.pop('tfm')
    # nPilotOS (Mesa ir3 on KGSL): camera frames in ion buffers are read by the GPU in place
    self.map_frames = uses_ir3()
    self.frame_maps = {}
    self.dcache_clean = None

  def validate_camera(self, client):
    actual = (client.width, client.height, client.stride, client.uv_offset)
    expected = (self.camera['width'], self.camera['height'], self.camera['stride'],
                self.camera['stride'] * self.camera['y_height'])
    if actual != expected:
      raise ValueError(f'Camera layout {actual} does not match compiled layout {expected}')

  def mapped_frame(self, frame):
    addr = frame.ctypes.data
    if (tensor := self.frame_maps.get(addr)) is None:
      tensor = self.frame_maps[addr] = Tensor.from_blob(addr, (self.frame_copy_size,), dtype=dtypes.uint8, device=self.device)
    if self.dcache_clean is None:
      from tinygrad.runtime.ops_qcom import dcache_flush
      self.dcache_clean = dcache_flush()
    # the GPU does not snoop the CPU cache: write back what the camera bridge wrote
    line = addr & ~63
    self.dcache_clean.fxn(ctypes.c_uint64(line), (addr + self.frame_copy_size - line + 63) // 64)
    return tensor

  def clear_frame_maps(self):
    if isinstance(self.run_warp, FrameJit):
      self.run_warp.clear()
    self.frame_maps.clear()

  def frame_inputs(self, frames, vision_buffers):
    # Camera frames are mapped only while they are VisionIPC buffers: the mappings are kept until
    # reset(), which modeld calls after reconnecting (the client remaps its buffers then).
    if vision_buffers and self.map_frames and frames[0].ctypes.data != frames[1].ctypes.data:
      try:
        return [self.mapped_frame(frame) for frame in frames]
      except (RuntimeError, MemoryError):
        # buffers the GPU cannot map (shm, without ion; tinygrad reports a failed map as MemoryError): copy them
        self.map_frames = False
        self.clear_frame_maps()
    for index, frame in enumerate(frames):
      np.copyto(self.frames[index], frame[:self.frame_copy_size])
    return self.frame_copies

  def run(self, frames, transforms, desire, traffic_convention, action_t, vision_buffers=False, night=(0.0, 0.0), in_control=True):
    started = time.perf_counter()
    for frame in frames:
      if frame.dtype != np.uint8 or frame.size < self.frame_copy_size:
        raise ValueError('Invalid NV12 camera frame')
    input_frames = self.frame_inputs(frames, vision_buffers)
    frames_mapped = input_frames is not self.frame_copies
    self.npy['tfm'][:] = transforms
    desire = np.asarray(desire, dtype=np.float32).copy()
    desire[0] = 0
    self.npy['desire'][:] = np.where(desire - self.prev_desire > .99, desire, 0)
    self.prev_desire[:] = desire
    self.npy['traffic_convention'][:] = traffic_convention
    self.npy['action_t'][:] = action_t
    if frames_mapped:
      # IR3 maps this buffer on the CPU. Synchronize and write just the transforms and model inputs
      # without scheduling a tinygrad copy for each frame.
      self.input_device_values.as_memoryview(allow_zero_copy=True)[:] = self.input_host_values
    else:
      self.input_device.copy_from(self.input_host)
    if self.image_filter is not None:
      # Updating the tables synchronizes the GPU. Do it before submitting the warp.
      self.image_filter.set_night(night)
    new_img = self.run_warp(input_frame_0=input_frames[0], input_frame_1=input_frames[1], M_inv=self.transforms)
    self.input_queues['new_img'] = self.image_filter.apply(new_img) if self.image_filter is not None else new_img
    use_remote = self.remote is not None and self.remote.wants_frame(in_control)
    if use_remote:
      self.remote.send(self.input_queues['new_img'].numpy(), self.npy, started)
    self.run_model(output_buffers=self.outputs, **self.input_queues)
    remote_output = self.remote.receive() if use_remote else None
    raw = self.prediction_buffer.numpy().reshape(self.outputs['outputs'].shape)[0]
    if not np.isfinite(raw).all():
      raise RuntimeError('Driving model returned non-finite output')
    for name, next_name in self.state_pairs.items():
      self.input_queues[name], self.outputs[next_name] = self.outputs[next_name], self.input_queues[name]
    self.remote_active = remote_output is not None
    if remote_output is None:
      self.remote_parsed = (None, None)
      return self.parse(raw, self.output_slices)
    # a late answer repeats the previous output, already parsed
    if remote_output[0] is not self.remote_parsed[0]:
      self.remote_parsed = (remote_output[0], self.parse(*remote_output))
    return self.remote_parsed[1]

  def parse(self, raw, output_slices):
    # The upstream parser mutates probability slices in place.
    prediction = raw.copy()
    parsed = self.parser.parse_outputs({name: raw[np.newaxis, section] for name, section in output_slices.items()})
    parsed['raw_pred'] = prediction
    return parsed

  def reset(self):
    Device.default.synchronize()
    self.clear_frame_maps()
    self.packed_input[:] = 0
    for name in self.state_pairs:
      self.input_queues[name].assign(0).realize()
    self.prev_desire[:] = 0
    self.remote_active = False
    self.remote_parsed = (None, None)
    if self.remote is not None:
      self.remote.reset()
    if self.image_filter is not None:
      self.image_filter.reset()
    Device.default.synchronize()

  def warmup(self):
    # the image filter's jit is captured on its second run (the driving model and warp come compiled)
    for _ in range(3 if self.image_filter is not None else 1):
      self.run([np.zeros(self.frame_copy_size, dtype=np.uint8)] * 2,
               np.repeat(np.eye(self.transform_rows, 3, dtype=np.float32)[None], 2, axis=0),
               np.zeros(ModelConstants.DESIRE_LEN, dtype=np.float32), np.zeros(2), np.zeros(2))
    self.reset()
