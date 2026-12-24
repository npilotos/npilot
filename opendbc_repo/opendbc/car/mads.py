"""
The npilot MADS vehicle layer tracks steering availability (CarState.exState.latMain) independently of cruise engagement.

Each vehicle supplies two inputs through CarStateBase.lat_main_inputs().
  - main is the vehicle's main signal, or None for vehicles controlled solely by a toggle button.
  - toggle is true on the rising edge of the steering toggle button in this cycle.
By default, main follows cruiseState.available and toggle is False, so latMain tracks the cruise main switch.
selfdrive/car/mads.py uses latMain to generate engagement and disengagement events.
"""


class MadsMainTracker:
  def __init__(self):
    self.lat_main = False
    self.prev_main: bool | None = None

  def update(self, main: bool | None, toggle: bool) -> bool:
    if main is not None:
      # Follow changes in the main signal and ignore any toggle in the same cycle.
      if main != self.prev_main:
        self.lat_main = main
      # Allow button toggles only while the main switch is on.
      elif toggle and main:
        self.lat_main = not self.lat_main
      self.prev_main = main
    elif toggle:
      self.lat_main = not self.lat_main
    return self.lat_main
