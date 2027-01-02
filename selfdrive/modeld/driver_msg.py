"""Official driver output decoding with op5's extended DriverStateV2 schema."""
import os
from openpilot.selfdrive.modeld.parse_model_outputs import safe_exp, sigmoid


def parse_driver_output(raw, slices):
  values = {name: raw[None, section] for name, section in slices.items()}
  parsed = {'wheel_on_right': sigmoid(values['wheel_on_right'])}
  for side in ('lhd', 'rhd'):
    face = values[f'face_descs_{side}']
    parsed[f'face_descs_{side}'] = face[:, :-6]
    parsed[f'face_descs_{side}_std'] = safe_exp(face[:, -6:])
    for name in ('face_prob', 'left_eye_prob', 'right_eye_prob', 'left_blink_prob',
                 'right_blink_prob', 'sunglasses_prob', 'using_phone_prob', 'sleep_prob'):
      parsed[f'{name}_{side}'] = sigmoid(values[f'{name}_{side}'])
  return parsed


def fill_driver_msg(msg, values, raw, frame_id, execution_time, gpu_execution_time):
  ds = msg.driverStateV2
  ds.frameId = frame_id
  ds.modelExecutionTime = execution_time
  ds.gpuExecutionTime = gpu_execution_time
  ds.wheelOnRightProb = float(values['wheel_on_right'][0, 0])
  for field, side in [('leftDriverData', 'lhd'), ('rightDriverData', 'rhd')]:
    data = getattr(ds, field)
    data.faceOrientation = values[f'face_descs_{side}'][0, :3].tolist()
    data.facePosition = values[f'face_descs_{side}'][0, 3:5].tolist()
    data.faceOrientationStd = values[f'face_descs_{side}_std'][0, :3].tolist()
    data.facePositionStd = values[f'face_descs_{side}_std'][0, 3:5].tolist()
    for target, source in [('faceProb', 'face_prob'), ('leftEyeProb', 'left_eye_prob'), ('rightEyeProb', 'right_eye_prob'),
                           ('leftBlinkProb', 'left_blink_prob'), ('rightBlinkProb', 'right_blink_prob'),
                           ('sunglassesProb', 'sunglasses_prob'), ('phoneProb', 'using_phone_prob'), ('sleepProb', 'sleep_prob')]:
      setattr(data, target, float(values[f'{source}_{side}'][0, 0]))
  if os.getenv('SEND_RAW_PRED'):
    ds.rawPredictions = raw.tobytes()
