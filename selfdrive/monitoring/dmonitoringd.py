#!/usr/bin/env python3
import cereal.messaging as messaging
from cereal import log
from openpilot.common.params import Params
from openpilot.common.realtime import config_realtime_process
from openpilot.selfdrive.monitoring.policy import DriverMonitoring
from openpilot.selfdrive.selfdrived.alertmanager import set_offroad_alert
from openpilot.selfdrive.selfdrived.events import Events


def fill_legacy_events(msg):
  state = msg.driverMonitoringState
  names = []
  if state.lockout or state.alwaysOnLockout:
    names.append(log.OnroadEvent.EventName.tooDistracted)
  level = state.alertLevel.raw
  if level:
    vision = state.activePolicy == 'vision'
    alerts = ('preDriverDistracted', 'promptDriverDistracted', 'driverDistracted') if vision else \
             ('preDriverUnresponsive', 'promptDriverUnresponsive', 'driverUnresponsive')
    names.append(getattr(log.OnroadEvent.EventName, alerts[level - 1]))
  events = Events()
  for name in names:
    events.add(name)
  state.events = events.to_msg()


def dmonitoringd_thread(sm=None, pm=None):
  config_realtime_process([0, 1, 2, 3], 5)
  params = Params()
  if pm is None:
    pm = messaging.PubMaster(['driverMonitoringState'])
  if sm is None:
    sm = messaging.SubMaster(['driverStateV2', 'liveCalibration', 'carState', 'selfdriveState', 'modelV2'], poll='driverStateV2')
  dm = DriverMonitoring(rhd_saved=params.get_bool('IsRhdDetected'), always_on=params.get_bool('AlwaysOnDM'))
  uncertainty_alerted = False
  while True:
    sm.update()
    if not sm.updated['driverStateV2']:
      continue
    valid = sm.all_checks()
    demo = params.get_bool('IsDriverViewEnabled')
    previous_lockout = dm.lockout_active
    if demo and sm.valid['driverStateV2']:
      dm.run_step(sm, demo=True)
    elif valid:
      dm.run_step(sm)
    if dm.lockout_active != previous_lockout:
      if dm.lockout_active:
        params.put_bool('DriverTooDistracted', True)
      else:
        params.remove('DriverTooDistracted')
    dat = dm.get_state_packet(valid=valid)
    fill_legacy_events(dat)
    if dat.driverMonitoringState.visionPolicyState.uncertainOffroadAlertPercent >= 100 and not uncertainty_alerted:
      set_offroad_alert('Offroad_DriverMonitoringUncertain', True)
      uncertainty_alerted = True
    pm.send('driverMonitoringState', dat)
    if sm['driverStateV2'].frameId % 40 == 1:
      dm.always_on = params.get_bool('AlwaysOnDM')
    if (sm['driverStateV2'].frameId % 6000 == 0 and not demo and
        dm.wheelpos_offsetter.filtered_stat.n > dm.settings._WHEELPOS_FILTER_MIN_COUNT and
        dm.wheel_on_right == (dm.wheelpos_offsetter.filtered_stat.M > dm.settings._WHEELPOS_THRESHOLD)):
      params.put_bool_nonblocking('IsRhdDetected', dm.wheel_on_right)


def main(sm=None, pm=None):
  dmonitoringd_thread(sm, pm)


if __name__ == '__main__':
  main()
