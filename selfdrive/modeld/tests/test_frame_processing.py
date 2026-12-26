import errno
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import numpy as np

from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.selfdrive.modeld.fill_model_msg import fill_xyz_poly
from openpilot.selfdrive.modeld.runners.driving_model import DrivingModel
from openpilot.selfdrive.modeld import npilot_image as image
from openpilot.selfdrive.modeld.runners.frame_jit import FrameJit
from tinygrad import Device, Tensor, TinyJit
from tinygrad.engine.jit import JitError


class TestFrameProcessing(unittest.TestCase):
  def test_camera_mapping_ownership(self):
    from tinygrad.runtime import ops_qcom as qcom

    dev = qcom.QCOMDevice.__new__(qcom.QCOMDevice)
    dev.fd, dev.synchronize = Mock(), Mock()
    allocator = qcom.QCOMAllocator(dev)
    frame = np.zeros(4096, dtype=np.uint8)
    mapping = SimpleNamespace(gpuaddr=0x10000)
    with patch.object(qcom, 'dcache_flush'), \
         patch.object(qcom.kgsl, 'IOCTL_KGSL_MAP_USER_MEM', side_effect=[mapping, OSError(errno.EFAULT, 'GPU pointer')]), \
         patch.object(qcom.kgsl, 'IOCTL_KGSL_SHAREDMEM_FREE') as unmap, \
         patch.object(qcom.kgsl, 'IOCTL_KGSL_GPUOBJ_FREE') as free:
      # A mapped camera frame and an already valid GPU pointer are both external buffers.
      for ptr in (frame.ctypes.data + 1, 0x20000):
        buf = qcom.Buffer('QCOM', 1024, qcom.dtypes.uint8, allocator=allocator)
        buf.allocate(external_ptr=ptr)
        buf.deallocate()
        unmap.assert_called_once_with(dev.fd, gpuaddr=mapping.gpuaddr)
      dev.synchronize.assert_called_once_with()
      free.assert_not_called()

  def test_input_bindings(self):
    run = FrameJit(TinyJit(lambda a, b: (a - b).contiguous()), {'a': (1,), 'b': (1,)})
    a, b = (Tensor(np.array([v], dtype=np.float32)).realize() for v in (8, 3))
    for _ in range(3):
      self.assertEqual(run(a=a, b=b).numpy().item(), 5)
    self.assertEqual(run(a=b, b=a).numpy().item(), -5)
    a._buffer().as_memoryview(allow_zero_copy=True)[:] = np.float32(11).tobytes()
    self.assertEqual(run(a=a, b=b).numpy().item(), 8)
    with self.assertRaises(JitError):
      run(a=a, b=Tensor(np.array([3], dtype=np.int32)).realize())
    with self.assertRaises(JitError):
      run(a=a, b=Tensor.zeros(2).contiguous().realize())
    run.clear()
    self.assertFalse(run.bindings)
    self.assertEqual(run(a=b, b=a).numpy().item(), -8)

  def test_lazy_input_is_evaluated_each_time(self):
    run = FrameJit(TinyJit(lambda x: (x + 1).contiguous()), {0: (1,)})
    a = Tensor(np.array([8], dtype=np.float32)).realize()
    for _ in range(3):
      run(a)
    for value in (8, 20, 60):
      a._buffer().as_memoryview(allow_zero_copy=True)[:] = np.float32(value).tobytes()
      self.assertEqual(run(a + 2).numpy().item(), value + 3)

  def test_reset_releases_frame_and_remote_state(self):
    model = DrivingModel.__new__(DrivingModel)
    model.packed_input = np.ones(4, dtype=np.uint8)
    model.prev_desire = np.ones(8, dtype=np.float32)
    model.state_pairs = {}
    model.run_warp = FrameJit(TinyJit(lambda x: x + 1), {0: (1,)})
    model.image_filter = image.ImageFilter((2, 6, 8, 8), Device.DEFAULT)
    model.image_filter.fresh = False
    model.frame_maps = {1: object()}
    model.run_warp.bindings[1] = object()
    model.image_filter.run.bindings[1] = object()
    model.remote = Mock()
    model.remote_active = True
    model.remote_parsed = (np.ones(2), {})
    model.reset()
    self.assertFalse(model.frame_maps or model.run_warp.bindings or model.image_filter.run.bindings)
    self.assertTrue(model.image_filter.fresh)
    self.assertFalse(model.remote_active)
    self.assertEqual(model.remote_parsed, (None, None))
    model.remote.reset.assert_called_once_with()

  def test_night_levels(self):
    filt = image.ImageFilter((2, 6, 8, 8), Device.DEFAULT)
    # Camera replay can install its own table before the filter's first call.
    filt.table = Tensor(np.zeros(512, dtype=np.uint8), device=Device.DEFAULT).realize()
    day = [image.brightness_table(c).astype(np.float32) for c in (image.BRIGHTNESS_CUBIC, image.BRIGHTNESS_CUBIC_WIDE)]
    night = [image.brightness_table(c).astype(np.float32) for c in (image.NIGHT_BRIGHTNESS_CUBIC, image.NIGHT_BRIGHTNESS_CUBIC_WIDE)]
    for level in [i / 100 for i in range(101)] + [-0.1, 1.2, 0.005, 0.495, 0.995]:
      pair = (level, 1 - level)
      filt.set_night(pair)
      values = [round(float(np.clip(v, 0, 1)), 2) for v in pair]
      table = np.concatenate([np.round(d + v * (n - d)) for d, n, v in zip(day, night, values, strict=True)])
      table = np.round(255 * (table / 255) ** image.OUTPUT_GAMMA).astype(np.uint8)
      gamma = [image.temporal_gamma(image.TEMPORAL_STRENGTH + v * (image.NIGHT_TEMPORAL_STRENGTH - image.TEMPORAL_STRENGTH)) for v in values]
      np.testing.assert_array_equal(filt.table.numpy(), table)
      np.testing.assert_array_equal(filt.gamma.numpy().ravel(), np.array(gamma, dtype=np.float32))

  def test_path_fit(self):
    rng = np.random.default_rng(42)
    for scale in (0, 1, 100):
      xyz = rng.normal(size=(ModelConstants.IDX_N, 15)).astype(np.float32)[:, :3] * scale
      path = SimpleNamespace()
      fill_xyz_poly(path, xyz)
      actual = np.array([path.xCoefficients, path.yCoefficients, path.zCoefficients]).T
      expected = np.polynomial.polynomial.polyfit(ModelConstants.T_IDXS, xyz, ModelConstants.POLY_PATH_DEGREE)
      np.testing.assert_allclose(actual, expected, rtol=1e-10, atol=1e-11)
