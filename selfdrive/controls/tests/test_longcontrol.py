from cereal import car, log
from openpilot.selfdrive.controls.lib.longcontrol import LongCtrlState, long_control_state_trans


class TestLongControlStateTransition:

  def test_stay_stopped(self):
    CP = car.CarParams.new_message()
    active = True
    current_state = LongCtrlState.stopping
    next_state = long_control_state_trans(CP, active, current_state, v_ego=0.1,
                             should_stop=True, brake_pressed=False, cruise_standstill=False)
    assert next_state == LongCtrlState.stopping
    next_state = long_control_state_trans(CP, active, current_state, v_ego=0.1,
                             should_stop=False, brake_pressed=True, cruise_standstill=False)
    assert next_state == LongCtrlState.stopping
    next_state = long_control_state_trans(CP, active, current_state, v_ego=0.1,
                             should_stop=False, brake_pressed=False, cruise_standstill=True)
    assert next_state == LongCtrlState.stopping
    next_state = long_control_state_trans(CP, active, current_state, v_ego=0.1,
                             should_stop=False, brake_pressed=False, cruise_standstill=False)
    assert next_state == LongCtrlState.pid
    active = False
    next_state = long_control_state_trans(CP, active, current_state, v_ego=0.1,
                             should_stop=False, brake_pressed=False, cruise_standstill=False)
    assert next_state == LongCtrlState.off

  def test_engage(self):
    CP = car.CarParams.new_message()
    active = True
    current_state = LongCtrlState.off
    next_state = long_control_state_trans(CP, active, current_state, v_ego=0.1,
                             should_stop=True, brake_pressed=False, cruise_standstill=False)
    assert next_state == LongCtrlState.stopping
    next_state = long_control_state_trans(CP, active, current_state, v_ego=0.1,
                             should_stop=False, brake_pressed=True, cruise_standstill=False)
    assert next_state == LongCtrlState.stopping
    next_state = long_control_state_trans(CP, active, current_state, v_ego=0.1,
                             should_stop=False, brake_pressed=False, cruise_standstill=True)
    assert next_state == LongCtrlState.stopping
    next_state = long_control_state_trans(CP, active, current_state, v_ego=0.1,
                             should_stop=False, brake_pressed=False, cruise_standstill=False)
    assert next_state == LongCtrlState.pid

  def test_stay_stopped_behind_stopped_lead(self):
    CP = car.CarParams.new_message()
    lead = log.RadarState.LeadData.new_message(status=True, vLeadK=0.0, dRel=10.)
    next_state = long_control_state_trans(CP, True, LongCtrlState.stopping, v_ego=0.0,
                             should_stop=False, brake_pressed=False, cruise_standstill=False, lead=lead)
    assert next_state == LongCtrlState.stopping

    lead = log.RadarState.LeadData.new_message(status=True, vLeadK=1.0, dRel=10.)
    next_state = long_control_state_trans(CP, True, LongCtrlState.stopping, v_ego=0.0,
                             should_stop=False, brake_pressed=False, cruise_standstill=False, lead=lead)
    assert next_state == LongCtrlState.pid

  def test_starting(self):
    CP = car.CarParams.new_message(startingState=True, vEgoStarting=0.5)
    next_state = long_control_state_trans(CP, True, LongCtrlState.stopping, v_ego=0.0,
                             should_stop=False, brake_pressed=False, cruise_standstill=False)
    assert next_state == LongCtrlState.starting
    next_state = long_control_state_trans(CP, True, LongCtrlState.starting, v_ego=0.1,
                             should_stop=False, brake_pressed=False, cruise_standstill=False)
    assert next_state == LongCtrlState.starting
    next_state = long_control_state_trans(CP, True, LongCtrlState.starting, v_ego=1.0,
                             should_stop=False, brake_pressed=False, cruise_standstill=False)
    assert next_state == LongCtrlState.pid
    next_state = long_control_state_trans(CP, True, LongCtrlState.starting, v_ego=0.1,
                             should_stop=True, brake_pressed=False, cruise_standstill=False)
    assert next_state == LongCtrlState.stopping
