"""Build the pinned driving model and its NV12 warp with the same runtime."""
import json
import os
import signal
import subprocess
import sys

from openpilot.selfdrive.modeld.runners.tinygrad_setup import MODELS_DIR, RUNTIME_ROOT, configure_runtime
from openpilot.selfdrive.modeld.runners.artifacts import built_artifacts, artifact_lock, load_manifest, runtime_hash, sha256


def compile_models():
  configure_runtime()
  manifest = load_manifest()
  for name, info in manifest['models'].items():
    if sha256(MODELS_DIR / name) != info['sha256']:
      raise ValueError(f'Model does not match manifest: {name}')
  if (RUNTIME_ROOT / 'REVISION').read_text().strip() != manifest['tinygrad_commit']:
    raise ValueError('Driving runtime does not match model_manifest.json')
  env = dict(os.environ, PYTHONPATH=str(RUNTIME_ROOT))
  compiler = RUNTIME_ROOT / 'examples' / 'openpilot'
  targets = [MODELS_DIR / name for name in built_artifacts()]
  temporary = [path.with_suffix('.pkl.tmp') for path in targets]
  build_path = MODELS_DIR / 'driving_build.json'
  build_temporary = build_path.with_suffix('.json.tmp')
  camera = manifest['camera']
  frame = (camera['width'], camera['height'], camera['stride'], camera['y_height'], camera['uv_height'],
           camera['stride'] * (camera['y_height'] + camera['uv_height']))
  try:
    subprocess.run([sys.executable, str(compiler / 'compile_onnx.py'), str(MODELS_DIR / 'driving_supercombo.onnx'),
                    str(temporary[0]), '--out-of-band', '--benchmark-runs', '1'], env=env, check=True)
    subprocess.run([sys.executable, str(compiler / 'compile_warp.py'), '--frame', ','.join(map(str, frame)),
                    '--warp-to', '512x256', '--layout', 'yuv420', '--frames', '2', '--split-frames',
                    '--blur-kernel', ','.join(map(str, camera.get('blur_kernel', []))),
                    *(['--road-shift'] if camera.get('road_shift') else []),
                    '--output', str(temporary[1]), '--benchmark-runs', '1'], env=env, check=True)
    if len(targets) > 2:
      subprocess.run([sys.executable, str(compiler / 'compile_onnx.py'), str(MODELS_DIR / 'dmonitoring_model.onnx'),
                      str(temporary[2]), '--out-of-band', '--benchmark-runs', '1'], env=env, check=True)
      subprocess.run([sys.executable, str(compiler / 'compile_warp.py'), '--frame', ','.join(map(str, frame)),
                      '--warp-to', '1440x960', '--layout', 'luma', '--border-fill', '16',
                      '--transform-device', 'NPY', '--output', str(temporary[3]), '--benchmark-runs', '1'], env=env, check=True)
    build = dict(models=manifest['models'], tinygrad_commit=manifest['tinygrad_commit'],
                 device=env['DEV'].split(':')[0], camera=camera, runtime_sha256=runtime_hash(),
                 artifacts={target.name: sha256(source) for source, target in zip(temporary, targets)})
    for source, target in zip(temporary, targets):
      source.replace(target)
    build_temporary.write_text(json.dumps(build, indent=2) + '\n')
    build_temporary.replace(build_path)
  finally:
    for path in temporary + [build_temporary]:
      path.unlink(missing_ok=True)


def stop_compilation(signum, frame):
  # Unwind subprocess.run (which kills/reaps its child) and temporary files
  # before releasing the exclusive artifact lock.
  raise SystemExit(128 + signum)


def main():
  signal.signal(signal.SIGTERM, stop_compilation)
  with artifact_lock(exclusive=True):
    compile_models()


if __name__ == '__main__':
  main()
