import threading
from opendbc.car.structs import car
from openpilot.cereal import messaging
from openpilot.selfdrive.ui.ui_state import ui_state


def restart_needed_callback(_=None):
  ui_state.params.put_bool("OnroadCycleRequested", True)


def set_alpha_longitudinal_enabled(enabled: bool) -> None:
  active_onroad_long = bool(
    not enabled
    and ui_state.started
    and ui_state.CP is not None
    and ui_state.CP.openpilotLongitudinalControl
    and not ui_state.CP.passive
  )
  ui_state.params.put_bool("AlphaLongitudinalEnabled", enabled, block=True)
  if not active_onroad_long:
    restart_needed_callback()
    return

  # Let card wake the stock radar on 0x7D0 and confirm 0x420/0x421 before cycling onroad.
  def _fallback_cycle():
    try:
      if ui_state.params.get_bool("AlphaLongitudinalEnabled") or not ui_state.started:
        return
      cp_bytes = ui_state.params.get("CarParams")
      if cp_bytes is not None and messaging.log_from_bytes(cp_bytes, car.CarParams).openpilotLongitudinalControl:
        restart_needed_callback()
    except Exception:
      restart_needed_callback()

  timer = threading.Timer(1.2, _fallback_cycle)
  timer.daemon = True
  timer.start()
