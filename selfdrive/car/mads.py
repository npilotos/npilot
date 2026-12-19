from cereal import log
from opendbc.car import structs

EventName = log.OnroadEvent.EventName


def add_mads_events(events, CS: structs.CarState, CS_prev, enabled: bool):
  lat_main = CS.exState.latMain
  lat_main_prev = CS_prev.exState.latMain
  cruise_on = CS.cruiseState.enabled and not CS_prev.cruiseState.enabled
  cruise_off = not CS.cruiseState.enabled and CS_prev.cruiseState.enabled

  # Vehicles can block engagement via blockPcmEnable. Hyundai CAN requires recent button input.
  if lat_main and not lat_main_prev and not CS.blockPcmEnable:
    events.add(EventName.pcmEnable)
  elif not lat_main:
    events.add(EventName.pcmDisable)
  elif cruise_on and not enabled and not CS.blockPcmEnable:
    # Engaging cruise restores steering after disengagement, for example after driver intervention.
    # This is the only way to re-engage on vehicles without a main button, such as Tesla.
    events.add(EventName.pcmEnable)
  elif cruise_on:
    events.add(EventName.cruiseOn)
  elif cruise_off:
    events.add(EventName.cruiseOff)
