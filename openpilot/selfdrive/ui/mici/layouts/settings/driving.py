import threading
from opendbc.car.hyundai.k3 import is_k3_vn
from openpilot.cereal import log
from openpilot.selfdrive.car.k3_diag import upload_k3_diag_bundle

from openpilot.system.ui.widgets.scroller import NavScroller
from openpilot.selfdrive.ui.mici.widgets.button import BigButton, BigParamControl, BigMultiParamToggle
from openpilot.selfdrive.ui.mici.widgets.dialog import BigDialog
from openpilot.system.ui.lib.application import gui_app
from openpilot.selfdrive.ui.layouts.settings.common import restart_needed_callback, set_alpha_longitudinal_enabled
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.selfdrive.ui.mici.layouts.settings.initial_cruise_speed import InitialCruiseSpeedButton

PERSONALITY_TO_INT = log.LongitudinalPersonality.schema.enumerants


class DrivingLayoutMici(NavScroller):
  def __init__(self):
    super().__init__()

    self._personality_toggle = BigMultiParamToggle("driving personality", "LongitudinalPersonality", ["aggressive", "standard", "relaxed"],
                                                   description="Standard is recommended.\n" +
                                                               "Aggressive follows closer, with firmer gas and braking.\n" +
                                                               "Relaxed follows at the same distance as Standard, with gentler acceleration.\n" +
                                                               "Use the steering wheel distance button on supported cars.")
    self._initial_cruise_speed = InitialCruiseSpeedButton()
    self._initial_cruise_speed.set_visible(lambda: ui_state.CP is not None and ui_state.has_longitudinal_control and not ui_state.CP.pcmCruise)
    ldw_toggle = BigParamControl("lane departure warnings", "IsLdwEnabled",
                                 description="Warn when you drift across a detected lane line.\n" +
                                             "Only above 31 mph (50 km/h), with no turn signal.")
    always_on_dm_toggle = BigParamControl("always-on driver monitor", "AlwaysOnDM", description="Monitor the driver even when openpilot is not engaged.")
    enable_openpilot = BigParamControl("enable openpilot", "OpenpilotEnabledToggle", toggle_callback=restart_needed_callback,
                                       description="Enable to use openpilot driver assistance.\n" +
                                                   "Disable to use your car's stock driver assistance.")

    self._scroller.add_widgets([
      self._personality_toggle,
      self._initial_cruise_speed,
      always_on_dm_toggle,
      ldw_toggle,
      enable_openpilot,
    ])

    # Toggle lists
    self._refresh_toggles = (
      ("IsLdwEnabled", ldw_toggle),
      ("AlwaysOnDM", always_on_dm_toggle),
      ("OpenpilotEnabledToggle", enable_openpilot),
    )

    # An older, prebuilt params library will not know these keys.
    self._k3_mads_brake: BigMultiParamToggle | None = None
    self._k3_curve_margin: BigMultiParamToggle | None = None
    self._k3_steer_max: BigMultiParamToggle | None = None
    self._k3_scc_curve: BigMultiParamToggle | None = None
    self._k3_long_mode: BigMultiParamToggle | None = None
    self._k3_uploading = False
    self._k3_upload_result: tuple[bool, str, str] | None = None
    all_keys = ui_state.params.all_keys()
    if b"K3CurveMarginMode" in all_keys:
      curve_options = ["off", "normal", "strong"]
      self._k3_curve_margin = BigMultiParamToggle("K3 curve margin", "K3CurveMarginMode",
                                                  curve_options,
                                                  description="Live tuning (no restart needed).\n" +
                                                              "Reduces inside lane-line hugging on both left and right curves.\n" +
                                                              "Normal is recommended; Strong adds extra margin on narrow lanes.")
      init_curve = ui_state.params.get("K3CurveMarginMode", return_default=True)
      if init_curve in (0, 1, 2):
        self._k3_curve_margin.set_value(curve_options[init_curve])
      self._k3_curve_margin.set_visible(lambda: ui_state.CP is not None and is_k3_vn(ui_state.CP))
      self._scroller.add_widgets([self._k3_curve_margin])

    if b"K3SteerMaxMode" in all_keys:
      steer_options = ["255 (stock)", "300 (med)", "360 (max)"]
      self._k3_steer_max = BigMultiParamToggle("K3 steer torque", "K3SteerMaxMode",
                                               steer_options,
                                               description="Live tuning (no restart needed).\n" +
                                                           "300 (med) adds +18% cornering torque; 360 (max) adds +41%.\n" +
                                                           "Preserves straight-line feel and auto-steps down if EPS faults.")
      init_steer = ui_state.params.get("K3SteerMaxMode", return_default=True)
      if init_steer in (0, 1, 2):
        self._k3_steer_max.set_value(steer_options[init_steer])
      self._k3_steer_max.set_visible(lambda: ui_state.CP is not None and is_k3_vn(ui_state.CP))
      self._scroller.add_widgets([self._k3_steer_max])

    if b"AlphaLongitudinalEnabled" in all_keys:
      def k3_alpha_visible():
        return (not ui_state.is_release and ui_state.CP is not None
                and is_k3_vn(ui_state.CP) and ui_state.CP.alphaLongitudinalAvailable)

      def on_k3_alpha_long_toggle(checked: bool):
        set_alpha_longitudinal_enabled(checked)
        self._update_toggles()

      alpha_long = BigParamControl("alpha longitudinal", "AlphaLongitudinalEnabled", toggle_callback=on_k3_alpha_long_toggle,
                                   description="Experimental openpilot gas, brake, and steering control (engage with SET -).\n" +
                                               "Disables stock radar/AEB while active; turning off wakes stock radar.")
      alpha_long.set_visible(k3_alpha_visible)
      alpha_long.set_enabled(lambda: not ui_state.engaged)
      self._scroller.add_widgets([alpha_long])
      self._refresh_toggles += (("AlphaLongitudinalEnabled", alpha_long),)

    if b"K3LongMode" in all_keys:
      long_options = ["AI E2E", "classic ACC"]
      self._k3_long_mode = BigMultiParamToggle("alpha E2E mode", "K3LongMode",
                                               long_options,
                                               description="Live tuning when alpha longitudinal is ON.\n" +
                                                           "AI E2E stops for red lights, intersections, and city traffic.\n" +
                                                           "Classic ACC uses lead car + curve speed for smooth highways.")
      init_long = ui_state.params.get("K3LongMode", return_default=True)
      if init_long in (0, 1):
        self._k3_long_mode.set_value(long_options[init_long])
      self._k3_long_mode.set_visible(lambda: ui_state.CP is not None and is_k3_vn(ui_state.CP) and ui_state.has_longitudinal_control)
      self._scroller.add_widgets([self._k3_long_mode])

    if b"K3SccCurveMode" in all_keys:
      scc_curve_options = ["off", "comfort", "sport"]
      self._k3_scc_curve = BigMultiParamToggle("SCC curve speed", "K3SccCurveMode",
                                               scc_curve_options,
                                               description="Live tuning for stock Radar SCC (alpha longitudinal OFF).\n" +
                                                           "Pulses virtual SET- before tight curves and RES+ on exit.\n" +
                                                           "Comfort slows earlier; Sport slows only for sharper turns.")
      init_scc_curve = ui_state.params.get("K3SccCurveMode", return_default=True)
      if init_scc_curve in (0, 1, 2):
        self._k3_scc_curve.set_value(scc_curve_options[init_scc_curve])
      self._k3_scc_curve.set_visible(lambda: (ui_state.CP is not None and is_k3_vn(ui_state.CP)
                                              and not ui_state.CP.dashcamOnly and not ui_state.has_longitudinal_control))
      self._scroller.add_widgets([self._k3_scc_curve])

    if b"K3LfaEnabled" in all_keys:
      def k3_visible():
        return (ui_state.CP is not None and is_k3_vn(ui_state.CP)
                and not ui_state.CP.dashcamOnly and not ui_state.has_longitudinal_control)

      def on_k3_mads_toggle(checked: bool):
        ui_state.params.put_bool("K3LfaEnabled", checked, block=True)
        restart_needed_callback()

      k3_lfa = BigParamControl("K3 MADS", "K3LfaEnabled", toggle_callback=on_k3_mads_toggle,
                               description="Experimental. Toggle steering independently with the LFA button.\n" +
                                           "Steering stays available when cruise is off or canceled.\n" +
                                           "Stopping at standstill disengages MADS.")
      k3_lfa.set_visible(k3_visible)
      k3_lfa.set_enabled(lambda: not ui_state.engaged)
      self._scroller.add_widgets([k3_lfa])
      self._refresh_toggles += (("K3LfaEnabled", k3_lfa),)

      if b"K3MadsBrakeMode" in all_keys:
        brake_options = ["remain active", "pause", "disengage"]

        def on_k3_brake_select(val: str):
          ui_state.params.put("K3MadsBrakeMode", brake_options.index(val), block=True)
          restart_needed_callback()

        self._k3_mads_brake = BigMultiParamToggle("MADS brake mode", "K3MadsBrakeMode",
                                                  brake_options,
                                                  select_callback=on_k3_brake_select,
                                                  description="Remain active keeps steering while braking.\n" +
                                                              "Pause suspends steering on brake and resumes on release.\n" +
                                                              "Disengage cancels MADS on brake.")
        self._k3_mads_brake.set_visible(k3_visible)
        self._k3_mads_brake.set_enabled(lambda: not ui_state.engaged)
        self._scroller.add_widgets([self._k3_mads_brake])

    last_log_code = (ui_state.params.get("K3LastLogUrl") or "") if b"K3LastLogUrl" in all_keys else ""
    self._k3_log_btn = BigButton(
      "send K3 log",
      last_log_code or "tap to upload",
      gui_app.texture("icons_mici/settings/device/update.png", 64, 75),
      description="Upload sanitized Kia K3 MADS and curve telemetry over Wi-Fi or 4G.\n" +
                  "Share the short code shown on screen for instant remote analysis.",
    )
    self._k3_log_btn.set_visible(lambda: ui_state.CP is None or is_k3_vn(ui_state.CP))
    self._k3_log_btn.set_enabled(lambda: not ui_state.engaged and not self._k3_uploading)
    self._k3_log_btn.set_click_callback(self._start_k3_log_upload)
    self._scroller.add_widgets([self._k3_log_btn])

    enable_openpilot.set_enabled(lambda: not ui_state.engaged)
    always_on_dm_toggle.set_enabled(not ui_state.params.get_bool("AlwaysOnDMLock"))

    if ui_state.params.get_bool("ShowDebugInfo"):
      gui_app.set_show_touches(True)
      gui_app.set_show_fps(True)

    ui_state.add_engaged_transition_callback(self._update_toggles)

  def _start_k3_log_upload(self):
    if self._k3_uploading or ui_state.engaged:
      return
    self._k3_uploading = True
    self._k3_upload_result = None
    self._k3_log_btn.set_value("uploading...")

    def worker():
      self._k3_upload_result = upload_k3_diag_bundle(ui_state.params, CP=ui_state.CP)

    threading.Thread(target=worker, name="k3_log_upload", daemon=True).start()

  def _update_state(self):
    super()._update_state()

    if self._k3_upload_result is not None:
      ok, short, detail = self._k3_upload_result
      self._k3_upload_result = None
      self._k3_uploading = False
      self._k3_log_btn.set_value(short)
      if ok:
        gui_app.push_widget(BigDialog("K3 log code", short))
      else:
        gui_app.push_widget(BigDialog("upload failed", detail))

    if ui_state.sm.updated["selfdriveState"]:
      personality = PERSONALITY_TO_INT[ui_state.sm["selfdriveState"].personality]
      if personality != ui_state.personality and ui_state.started:
        self._personality_toggle.set_value(self._personality_toggle._options[personality])
      ui_state.personality = personality

  def show_event(self):
    super().show_event()
    self._update_toggles()

  def _update_toggles(self):
    ui_state.update_params()
    self._initial_cruise_speed.refresh()

    if ui_state.CP is not None:
      self._personality_toggle.set_visible(ui_state.has_longitudinal_control)

    # Refresh toggles from params to mirror external changes
    for key, item in self._refresh_toggles:
      item.set_checked(ui_state.params.get_bool(key))
    if self._k3_mads_brake is not None:
      mode_idx = ui_state.params.get("K3MadsBrakeMode", return_default=True) or 0
      if 0 <= mode_idx < len(self._k3_mads_brake._options):
        self._k3_mads_brake.set_value(self._k3_mads_brake._options[mode_idx])
    if self._k3_curve_margin is not None:
      curve_idx = ui_state.params.get("K3CurveMarginMode", return_default=True)
      if curve_idx is None:
        curve_idx = 1
      if 0 <= curve_idx < len(self._k3_curve_margin._options):
        self._k3_curve_margin.set_value(self._k3_curve_margin._options[curve_idx])
    if self._k3_steer_max is not None:
      steer_idx = ui_state.params.get("K3SteerMaxMode", return_default=True)
      if steer_idx is None:
        steer_idx = 1
      if 0 <= steer_idx < len(self._k3_steer_max._options):
        self._k3_steer_max.set_value(self._k3_steer_max._options[steer_idx])
    if self._k3_scc_curve is not None:
      scc_idx = ui_state.params.get("K3SccCurveMode", return_default=True)
      if scc_idx is None:
        scc_idx = 1
      if 0 <= scc_idx < len(self._k3_scc_curve._options):
        self._k3_scc_curve.set_value(self._k3_scc_curve._options[scc_idx])
    if self._k3_long_mode is not None:
      long_idx = ui_state.params.get("K3LongMode", return_default=True)
      if long_idx is None:
        long_idx = 0
      if 0 <= long_idx < len(self._k3_long_mode._options):
        self._k3_long_mode.set_value(self._k3_long_mode._options[long_idx])
