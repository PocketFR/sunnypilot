"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import raylib_nb as rl

from openpilot.cereal import custom
from openpilot.selfdrive.ui.mici.onroad.hud_renderer import WHEEL_WHITE, HudRenderer
from openpilot.selfdrive.ui.sunnypilot.onroad.blind_spot_indicators import BlindSpotIndicators
from openpilot.selfdrive.ui.ui_state import ui_state, UIStatus

SpeedLimitAssistState = custom.LongitudinalPlanSP.SpeedLimit.AssistState
_SLA_ACTIVE_STATES = (SpeedLimitAssistState.active, SpeedLimitAssistState.adapting)

WHEEL_BLUE = rl.Color(0, 150, 255, 255)   # SLA tient la vitesse
WHEEL_GREEN_SP = rl.Color(0, 220, 0, 255)  # regulateur engage, SLA inactif


class HudRendererSP(HudRenderer):
  def _wheel_status_colors(self) -> dict[UIStatus, rl.Color]:
    """Le code couleur de mici-perso : blanc tant qu'openpilot n'est pas engage (le MADS seul compris),
    vert engage, bleu quand l'assistant de limitation de vitesse tient la vitesse. L'orange des
    alertes et le fondu entre etats restent ceux de l'amont."""
    sla_state = ui_state.sm['longitudinalPlanSP'].speedLimit.assist.state
    engaged = WHEEL_BLUE if sla_state in _SLA_ACTIVE_STATES else WHEEL_GREEN_SP
    return {UIStatus.ENGAGED: engaged, UIStatus.LONG_ONLY: engaged, UIStatus.LAT_ONLY: WHEEL_WHITE,
            UIStatus.OVERRIDE: WHEEL_WHITE, UIStatus.DISENGAGED: WHEEL_WHITE}

  def __init__(self):
    super().__init__()
    self.blind_spot_indicators = BlindSpotIndicators()
    self._sp_engaged: bool = False

  def _update_state(self) -> None:
    super()._update_state()
    self.blind_spot_indicators.update()

    sp_engaged = ui_state.engaged
    if sp_engaged != self._sp_engaged:
      self._chestnut_fade_time = rl.get_time() if sp_engaged else 0
    self._sp_engaged = sp_engaged

  def _render(self, rect: rl.Rectangle) -> None:
    super()._render(rect)
    self.blind_spot_indicators.render(rect)
