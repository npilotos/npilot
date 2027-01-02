"""Keep the driving model's pinned runtime separate from the legacy runtime."""
import os
from pathlib import Path
import sys

RUNTIME_ROOT = Path(__file__).resolve().parent / 'tinygrad_runtime'
MODELS_DIR = Path(__file__).resolve().parents[1] / 'models'


def uses_ir3():
  # Adreno a6xx without the comma OpenCL stack (nPilotOS): Mesa ir3, and no DM models
  # (DM is off on nPilotOS for now; the DM model itself runs under ir3).
  return not Path('/TICI').exists() and Path('/dev/kgsl-3d0').exists()


def configure_runtime():
  if sys.version_info < (3, 11):
    raise RuntimeError('The driving model requires Python 3.11 or later')
  if 'tinygrad' in sys.modules and not Path(sys.modules['tinygrad'].__file__).resolve().is_relative_to(RUNTIME_ROOT):
    raise RuntimeError('A different tinygrad runtime was imported before modeld')
  if str(RUNTIME_ROOT) not in sys.path:
    sys.path.insert(0, str(RUNTIME_ROOT))
  if Path('/TICI').exists():
    os.environ['DEV'] = 'QCOM'
  elif uses_ir3():
    os.environ['DEV'] = 'QCOM:IR3'
  else:
    os.environ['DEV'] = 'CPU:LLVM'
  if Path('/TICI').exists() or uses_ir3():
    for key, value in {'IMAGE': '1', 'FLOAT16': '1', 'NOLOCALS': '1',
                       'JIT_BATCH_SIZE': '0', 'OPENPILOT_HACKS': '1'}.items():
      os.environ[key] = value


# Bootstrap the pinned runtime before importing any of its modules.
configure_runtime()
