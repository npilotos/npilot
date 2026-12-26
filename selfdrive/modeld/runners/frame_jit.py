from tinygrad import Tensor
from tinygrad.engine.jit import JitError, _prepare_jit_inputs
from tinygrad.helpers import JIT, disable_gc


class FrameJit:
  """Reuse the pinned TinyJit runtime's input bindings for recurring frame buffers."""
  def __init__(self, jit, shapes):
    self.jit = jit
    self.shapes = shapes
    self.captured = jit.captured
    self.bindings = {}

  def clear(self):
    self.bindings.clear()

  @disable_gc()
  def __call__(self, *args: Tensor, **kwargs: Tensor):
    captured = self.jit.captured
    if captured is not self.captured:
      self.clear()
      self.captured = captured
    if not JIT:
      return self.jit(*args, **kwargs)

    # A UOp identifies the view as well as the buffer. Only the bindings are cached, never the pixel values.
    key = (tuple(t.uop for t in args), tuple((k, t.uop) for k, t in kwargs.items()))
    if key not in self.bindings:
      # TinyJit replaces a plain input buffer with a shapeless placeholder when matching graphs.
      shapes: dict[int | str, tuple] = {i: t.shape for i, t in enumerate(args)}
      shapes.update({k: t.shape for k, t in kwargs.items()})
      if shapes != self.shapes:
        raise JitError(f"Expected frame shapes {self.shapes}, got {shapes}")
      # A lazy expression can be reused with different input values. Let TinyJit realize it on every call.
      if captured is None or any(not t.uop.is_realized for t in (*args, *kwargs.values())):
        return self.jit(*args, **kwargs)
      buffers, variables, names, info = _prepare_jit_inputs(args, kwargs)
      if names != captured.expected_names or info != captured.expected_input_info:
        raise JitError("Frame inputs do not match the captured graph")
      # Bound references even if a caller supplies new tensors outside the VisionIPC buffer pool.
      if len(self.bindings) >= 128:
        self.clear()
      self.bindings[key] = buffers, variables
    return captured(*self.bindings[key])
