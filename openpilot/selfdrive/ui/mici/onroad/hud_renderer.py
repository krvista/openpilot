import math
import pyray as rl
from dataclasses import dataclass
from openpilot.common.constants import CV
from openpilot.selfdrive.ui.mici.onroad.torque_bar import TorqueBar
from openpilot.selfdrive.ui.ui_state import ui_state, UIStatus
from openpilot.system.ui.lib.application import gui_app, FontWeight
from openpilot.system.ui.lib.multilang import tr
from openpilot.system.ui.lib.text_measure import measure_text_cached
from openpilot.system.ui.widgets import Widget
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.cereal import log

EventName = log.OnroadEvent.EventName

# Constants
SET_SPEED_NA = 255
KM_TO_MILE = 0.621371
CRUISE_DISABLED_CHAR = '–'

SET_SPEED_PERSISTENCE = 2.5  # seconds

# i6n Phase 142 (ui-6, owner decision): a droplet next to the steering wheel icon while the car controller's rain mode is
# on (wiper-driven Phase 37a / 133 / 143: lower gains and climb rates). Display only. A missing / stale / invalid
# carStateSP or an old log without the fields reads 'off' (no droplet). Kill: RAIN_DROPLET_SHOWN = False.
# Phase 143 (owner 12-10: "too small to see"): 2.5x larger (44 x 55 px, was 18 x 22), bright sky-blue fill with a white
# highlight and a dark outline so it reads on sky, road and wet glare alike; drawn while carStateSP.rainActive is set, at
# FULL opacity once the 3 s on-blend is over (rainWeight >= RAIN_DROPLET_FULL_W = the weight after one up tau), from 40 %
# at the first frame; no longer tied to the wheel icon's fade (it stays while disengaged); moved to the bottom-right
# corner (droplet_center) where nothing else is drawn except two transient icons it yields to. Off as soon as rain mode
# ends (Phase 142 kept it through the 10 s weight decay).
RAIN_DROPLET_SHOWN = True
RAIN_DROPLET_RADIUS = 22         # px, the round part (the droplet is 2 r wide, 2.5 r tall)
RAIN_DROPLET_EGPU_HOLD_S = 0.2   # the droplet stays hidden this long after the eGPU model icon was last drawn
RAIN_DROPLET_OUTLINE = 3         # px dark outline
RAIN_DROPLET_COLOR = (90, 190, 255)
RAIN_DROPLET_OUTLINE_COLOR = (0, 20, 45)
RAIN_DROPLET_HIGHLIGHT_COLOR = (235, 248, 255)
RAIN_DROPLET_START_ALPHA = 0.4   # opacity on the first rain-mode frame
RAIN_DROPLET_FULL_W = 1.0 - math.exp(-1.0)   # rain_w after one RAIN_RAMP_UP_TAU_S (3 s): full opacity from here


def rain_weight(sm) -> float:
  """carStateSP.rainWeight clamped to 0..1; 0 when carStateSP is missing, stale, invalid or has no such field."""
  try:
    if not (sm.alive['carStateSP'] and sm.valid['carStateSP']):
      return 0.0
    w = float(getattr(sm['carStateSP'], 'rainWeight', 0.0))
  except (KeyError, AttributeError, TypeError, ValueError):
    return 0.0
  if not math.isfinite(w):
    return 0.0
  return min(1.0, max(0.0, w))


def rain_active(sm) -> bool:
  """Phase 143: carStateSP.rainActive; False when carStateSP is missing, stale, invalid or has no such field (old log)."""
  try:
    if not (sm.alive['carStateSP'] and sm.valid['carStateSP']):
      return False
    return getattr(sm['carStateSP'], 'rainActive', False) is True
  except (KeyError, AttributeError, TypeError):
    return False


def rain_droplet_alpha(active: bool, w: float) -> int:
  """0..255 opacity of the droplet: 0 unless rain mode is active; ramps from RAIN_DROPLET_START_ALPHA to 255 during the
  on-blend (rain weight 0 .. RAIN_DROPLET_FULL_W, the first 3 s), then 255"""
  if not RAIN_DROPLET_SHOWN or not active:
    return 0
  w = w if math.isfinite(w) else 0.0
  f = RAIN_DROPLET_START_ALPHA + (1.0 - RAIN_DROPLET_START_ALPHA) * min(1.0, max(0.0, w) / RAIN_DROPLET_FULL_W)
  return int(round(255 * min(1.0, f)))


def droplet_center(rect, wheel_w: float, wheel_h: float):
  """Phase 143: the droplet's bounding-box centre at the mici resolution: the bottom-right corner of the camera view, the
  mirror image of the wheel icon (21 px from the side, its box bottom 14 px from the bottom). The other places were
  taken: the top left (set-speed box, DM icon, alert text), above / beside the wheel (alert text, set-speed box 'MAX', the
  lane-change arrow band, the critical exclamation point, the torque bar from x ~107 at full torque). Here it is clear of
  the torque bar (bottom centre, right end x ~392 of the 476 px view), the alert icons (top) and the rounded corner;
  it shares the corner only with the eGPU model icon and the sunnypilot right blind-spot indicator, and is hidden while
  either is up."""
  cx = int(rect.x + rect.width - 21 - wheel_w / 2)
  bottom = int(rect.y + rect.height - 14) - RAIN_DROPLET_OUTLINE
  return cx, bottom - 1.25 * RAIN_DROPLET_RADIUS


def droplet_points(cx: float, cy: float, r: float):
  """the droplet's outline pieces for a round part of radius r: (tip, left tangent, right tangent, circle centre).
  The shape's bounding box (2 r x 2.5 r) is centred on (cx, cy); the tip is 1.5 r above the circle centre and the sides
  touch the circle at +-(0.745 r, -0.667 r) (-41.8 / 221.8 deg)."""
  ccy = cy + 0.25 * r
  return ((cx, ccy - 1.5 * r), (cx - 0.745 * r, ccy - 0.667 * r), (cx + 0.745 * r, ccy - 0.667 * r), (cx, ccy))


@dataclass(frozen=True)
class FontSizes:
  current_speed: int = 176
  speed_unit: int = 66
  max_speed: int = 36
  set_speed: int = 112


@dataclass(frozen=True)
class Colors:
  WHITE = rl.WHITE
  WHITE_TRANSLUCENT = rl.Color(255, 255, 255, 200)


FONT_SIZES = FontSizes()
COLORS = Colors()


class TurnIntent(Widget):
  FADE_IN_ANGLE = 30  # degrees

  def __init__(self):
    super().__init__()
    self._pre = False
    self._turn_intent_direction: int = 0

    self._turn_intent_alpha_filter = FirstOrderFilter(0, 0.05, 1 / gui_app.target_fps)
    self._turn_intent_rotation_filter = FirstOrderFilter(0, 0.1, 1 / gui_app.target_fps)

    self._txt_turn_intent_left: rl.Texture = gui_app.texture('icons_mici/turn_intent_left.png', 50, 20)
    self._txt_turn_intent_right: rl.Texture = gui_app.texture('icons_mici/turn_intent_left.png', 50, 20, flip_x=True)

  def _render(self, _):
    if self._turn_intent_alpha_filter.x > 1e-2:
      turn_intent_texture = self._txt_turn_intent_right if self._turn_intent_direction == 1 else self._txt_turn_intent_left
      src_rect = rl.Rectangle(0, 0, turn_intent_texture.width, turn_intent_texture.height)
      dest_rect = rl.Rectangle(self._rect.x + self._rect.width / 2, self._rect.y + self._rect.height / 2,
                               turn_intent_texture.width, turn_intent_texture.height)

      origin = (turn_intent_texture.width / 2, self._rect.height / 2)
      color = rl.Color(255, 255, 255, int(255 * self._turn_intent_alpha_filter.x))
      rl.draw_texture_pro(turn_intent_texture, src_rect, dest_rect, origin, self._turn_intent_rotation_filter.x, color)

  def _update_state(self) -> None:
    sm = ui_state.sm

    left = any(e.name == EventName.preLaneChangeLeft for e in sm['onroadEvents'])
    right = any(e.name == EventName.preLaneChangeRight for e in sm['onroadEvents'])
    if left or right:
      # pre lane change
      if not self._pre:
        self._turn_intent_rotation_filter.x = self.FADE_IN_ANGLE if left else -self.FADE_IN_ANGLE

      self._pre = True
      self._turn_intent_direction = -1 if left else 1
      self._turn_intent_alpha_filter.update(1)
      self._turn_intent_rotation_filter.update(0)
    elif any(e.name == EventName.laneChange for e in sm['onroadEvents']):
      # fade out and rotate away
      self._pre = False
      self._turn_intent_alpha_filter.update(0)

      if self._turn_intent_direction == 0:
        # unknown. missed pre frame?
        self._turn_intent_rotation_filter.update(0)
      else:
        self._turn_intent_rotation_filter.update(self._turn_intent_direction * self.FADE_IN_ANGLE)
    else:
      # didn't complete lane change, just hide
      self._pre = False
      self._turn_intent_direction = 0
      self._turn_intent_alpha_filter.update(0)
      self._turn_intent_rotation_filter.update(0)


class HudRenderer(Widget):
  def __init__(self):
    super().__init__()
    """Initialize the HUD renderer."""
    self.is_cruise_set: bool = False
    self.is_cruise_available: bool = True
    self.set_speed: float = SET_SPEED_NA
    self._set_speed_changed_time: float = 0
    self.speed: float = 0.0
    self.v_ego_cluster_seen: bool = False
    self._engaged: bool = False
    self._small_model_engaged: bool = False
    self._egpu_fade_time: float = 0

    self._can_draw_top_icons = True
    self._show_wheel_critical = False

    self._font_bold: rl.Font = gui_app.font(FontWeight.BOLD)
    self._font_medium: rl.Font = gui_app.font(FontWeight.MEDIUM)
    self._font_semi_bold: rl.Font = gui_app.font(FontWeight.SEMI_BOLD)
    self._font_display: rl.Font = gui_app.font(FontWeight.DISPLAY)

    self._turn_intent = TurnIntent()
    self._torque_bar = TorqueBar()

    self._txt_wheel: rl.Texture = gui_app.texture('icons_mici/wheel.png', 50, 50)
    self._txt_wheel_critical: rl.Texture = gui_app.texture('icons_mici/wheel_critical.png', 50, 50)
    self._txt_exclamation_point: rl.Texture = gui_app.texture('icons_mici/exclamation_point.png', 9, 44)
    self._txt_egpu: rl.Texture = gui_app.texture('icons_mici/egpu.png', 60, 44)
    self._txt_egpu_green: rl.Texture = gui_app.texture('icons_mici/egpu_green.png', 60, 44)
    self._txt_egpu_orange: rl.Texture = gui_app.texture('icons_mici/egpu_orange.png', 60, 44)
    self._txt_egpu_crossed: rl.Texture = gui_app.texture('icons_mici/egpu_crossed.png', 60, 52)
    self._egpu_icon: rl.Texture | None = None
    self._egpu_drawn_t: float = -1e9   # Phase 143: when the eGPU model icon was last drawn (the rain droplet yields)

    self._wheel_alpha_filter = FirstOrderFilter(0, 0.05, 1 / gui_app.target_fps)
    self._wheel_y_filter = FirstOrderFilter(0, 0.1, 1 / gui_app.target_fps)

    self._set_speed_alpha_filter = FirstOrderFilter(0.0, 0.1, 1 / gui_app.target_fps)
    self._egpu_alpha_filter = FirstOrderFilter(0.0, 0.1, 1 / gui_app.target_fps)

  def set_wheel_critical_icon(self, critical: bool):
    """Set the wheel icon to critical or normal state."""
    self._show_wheel_critical = critical

  def set_can_draw_top_icons(self, can_draw_top_icons: bool):
    """Set whether to draw the top part of the HUD."""
    self._can_draw_top_icons = can_draw_top_icons

  def drawing_top_icons(self) -> bool:
    # whether we're drawing any top icons currently
    return bool(self._set_speed_alpha_filter.x > 1e-2)

  def _update_state(self) -> None:
    """Update HUD state based on car state and controls state."""
    sm = ui_state.sm
    if sm.recv_frame["carState"] < ui_state.started_frame:
      self.is_cruise_set = False
      self.set_speed = SET_SPEED_NA
      self.speed = 0.0
      return

    controls_state = sm['controlsState']
    car_state = sm['carState']

    v_cruise_cluster = car_state.vCruiseCluster
    set_speed = (
      controls_state.deprecated.vCruise if v_cruise_cluster == 0.0 else v_cruise_cluster
    )
    engaged = sm['selfdriveState'].enabled
    if (engaged and not self._engaged and not ui_state.usbgpu_loading and ui_state.usbgpu_active is not True and
        ui_state.sm.recv_frame['modelV2'] > ui_state.started_frame):
      self._small_model_engaged = True
    if engaged != self._engaged:
      self._egpu_fade_time = rl.get_time() if engaged else 0
    if (set_speed != self.set_speed and engaged) or (engaged and not self._engaged):
      self._set_speed_changed_time = rl.get_time()
    self._engaged = engaged
    self.set_speed = set_speed
    self.is_cruise_set = 0 < self.set_speed < SET_SPEED_NA
    self.is_cruise_available = self.set_speed != -1

    v_ego_cluster = car_state.vEgoCluster
    self.v_ego_cluster_seen = self.v_ego_cluster_seen or v_ego_cluster != 0.0
    v_ego = v_ego_cluster if self.v_ego_cluster_seen else car_state.vEgo
    speed_conversion = CV.MS_TO_KPH if ui_state.is_metric else CV.MS_TO_MPH
    self.speed = max(0.0, v_ego * speed_conversion)

  def _render(self, rect: rl.Rectangle) -> None:
    """Render HUD elements to the screen."""

    self._torque_bar.render(rect)

    if self.is_cruise_set:
      self._draw_set_speed(rect)

    if ui_state.usbgpu and ui_state.usbgpu_compiled:
      self._draw_model_source(rect)

    self._draw_steering_wheel(rect)

  def _draw_model_source(self, rect: rl.Rectangle) -> None:
    if ui_state.sm.recv_frame['selfdriveState'] < ui_state.started_frame:
      return

    big_failed = (ui_state.usbgpu_active is False or not ui_state.sm['deviceState'].chestnutPresent or
                  (ui_state.usbgpu_active is True and ui_state.sm.recv_frame['modelV2'] > ui_state.started_frame and
                   not ui_state.sm.alive['modelV2']) or
                  (ui_state.usbgpu_active is None and ui_state.sm.recv_frame['modelV2'] > ui_state.started_frame))
    self._small_model_engaged &= big_failed
    loading = ui_state.usbgpu_loading or (ui_state.usbgpu_active is None and not big_failed)
    if loading:
      pulse = 0.5 - 0.5 * math.cos(rl.get_time() * 6.0)
      icon = self._txt_egpu
      opacity = 0.35 + 0.65 * pulse
    elif self._small_model_engaged:
      icon = self._txt_egpu_crossed
      opacity = 0.65
    elif big_failed:
      icon = self._txt_egpu_orange
      opacity = 1.0
    else:
      icon = self._txt_egpu_green
      opacity = 1.0

    if icon is not self._egpu_icon:
      self._egpu_fade_time = rl.get_time()
      self._egpu_icon = icon
    alpha = self._egpu_alpha_filter.update(loading or 0 < rl.get_time() - self._egpu_fade_time < SET_SPEED_PERSISTENCE)
    if alpha < 1e-2:
      return
    self._egpu_drawn_t = rl.get_time()   # Phase 143: the rain droplet shares this corner and yields

    pos = rl.Vector2(rect.x + rect.width - 10 - icon.width,
                     rect.y + rect.height - 14 - (self._txt_wheel.height + icon.height) / 2)
    rl.draw_texture_ex(icon, pos, 0.0, 1.0, rl.Color(255, 255, 255, int(255 * opacity * alpha)))

  def _draw_steering_wheel(self, rect: rl.Rectangle) -> None:
    wheel_txt = self._txt_wheel_critical if self._show_wheel_critical else self._txt_wheel

    bsm_detected = self._has_blind_spot_detected() if gui_app.sunnypilot_ui() else False

    if self._show_wheel_critical:
      self._wheel_alpha_filter.update(255)
      self._wheel_y_filter.update(0)
    else:
      if ui_state.status == UIStatus.DISENGAGED or bsm_detected:
        self._wheel_alpha_filter.update(0)
        self._wheel_y_filter.update(wheel_txt.height / 2)
      else:
        self._wheel_alpha_filter.update(255 * 0.9)
        self._wheel_y_filter.update(0)

    # pos
    pos_x = int(rect.x + 21 + wheel_txt.width / 2)
    pos_y = int(rect.y + rect.height - 14 - wheel_txt.height / 2 + self._wheel_y_filter.x)
    rotation = -ui_state.sm['carState'].steeringAngleDeg

    turn_intent_margin = 25
    self._turn_intent.render(rl.Rectangle(
      pos_x - wheel_txt.width / 2 - turn_intent_margin,
      pos_y - wheel_txt.height / 2 - turn_intent_margin,
      wheel_txt.width + turn_intent_margin * 2,
      wheel_txt.height + turn_intent_margin * 2,
    ))

    src_rect = rl.Rectangle(0, 0, wheel_txt.width, wheel_txt.height)
    dest_rect = rl.Rectangle(pos_x, pos_y, wheel_txt.width, wheel_txt.height)
    origin = (wheel_txt.width / 2, wheel_txt.height / 2)

    # color and draw
    color = rl.Color(255, 255, 255, int(self._wheel_alpha_filter.x))
    rl.draw_texture_pro(wheel_txt, src_rect, dest_rect, origin, rotation, color)

    if self._show_wheel_critical:
      # Draw exclamation point icon
      EXCLAMATION_POINT_SPACING = 10
      exclamation_pos_x = pos_x - self._txt_exclamation_point.width / 2 + wheel_txt.width / 2 + EXCLAMATION_POINT_SPACING
      exclamation_pos_y = pos_y - self._txt_exclamation_point.height / 2
      rl.draw_texture_ex(self._txt_exclamation_point, rl.Vector2(exclamation_pos_x, exclamation_pos_y), 0.0, 1.0, rl.WHITE)

    # Phase 143: yields to the blind-spot indicator and the eGPU model icon (both drawn in its corner)
    egpu_up = rl.get_time() - getattr(self, '_egpu_drawn_t', -1e9) < RAIN_DROPLET_EGPU_HOLD_S
    alpha = 0 if (bsm_detected or egpu_up) else rain_droplet_alpha(rain_active(ui_state.sm), rain_weight(ui_state.sm))
    self._draw_rain_droplet(*droplet_center(rect, wheel_txt.width, wheel_txt.height), alpha)

  @staticmethod
  def _draw_rain_droplet(cx: float, cy: float, alpha: int) -> None:
    """Phase 142 / 143: a droplet (round bottom, pointed top) whose bounding box is centred at (cx, cy): a dark outline
    (the same shape RAIN_DROPLET_OUTLINE px larger), the sky-blue fill, a white highlight; nothing when alpha is 0.
    The kite (tip / tangents / centre) plus the lower sector between the tangents tile each shape without overlap."""
    if alpha <= 0:
      return
    r, o = RAIN_DROPLET_RADIUS, RAIN_DROPLET_OUTLINE
    for rr, col in ((r + o, rl.Color(*RAIN_DROPLET_OUTLINE_COLOR, int(alpha * 0.9))), (r, rl.Color(*RAIN_DROPLET_COLOR, alpha))):
      # the outline shape shares the fill's circle centre, so its edge is o px out all round (1.5 o at the tip)
      tip, left, right, centre = (rl.Vector2(x, y) for x, y in droplet_points(cx, cy - 0.25 * (rr - r), rr))
      rl.draw_triangle(tip, left, right, col)
      rl.draw_triangle(right, left, centre, col)
      rl.draw_circle_sector(centre, rr, -41.8, 221.8, 32, col)
    # highlight: a small bright spot on the upper left of the round part
    _, _, _, (ccx, ccy) = droplet_points(cx, cy, r)
    rl.draw_circle(int(ccx - 0.38 * r), int(ccy - 0.30 * r), max(2.0, 0.24 * r), rl.Color(*RAIN_DROPLET_HIGHLIGHT_COLOR, alpha))

  def _draw_set_speed(self, rect: rl.Rectangle) -> None:
    """Draw the MAX speed indicator box."""
    alpha = self._set_speed_alpha_filter.update(0 < rl.get_time() - self._set_speed_changed_time < SET_SPEED_PERSISTENCE and
                                                self._can_draw_top_icons and self._engaged)
    if alpha < 1e-2:
      return

    x = rect.x
    y = rect.y

    # draw drop shadow
    circle_radius = 162 // 2
    rl.draw_circle_gradient(rl.Vector2(x + circle_radius, y + circle_radius), circle_radius,
                            rl.Color(0, 0, 0, int(255 / 2 * alpha)), rl.BLANK)

    set_speed_color = rl.Color(255, 255, 255, int(255 * 0.9 * alpha))
    max_color = rl.Color(255, 255, 255, int(255 * 0.9 * alpha))

    set_speed = self.set_speed
    if self.is_cruise_set and not ui_state.is_metric:
      set_speed *= KM_TO_MILE

    set_speed_text = CRUISE_DISABLED_CHAR if not self.is_cruise_set else str(round(set_speed))
    rl.draw_text_ex(
      self._font_display,
      set_speed_text,
      rl.Vector2(x + 13 + 4, y + 3 - 8 - 3 + 4),
      FONT_SIZES.set_speed,
      0,
      set_speed_color,
    )

    max_text = tr("MAX")
    rl.draw_text_ex(
      self._font_semi_bold,
      max_text,
      rl.Vector2(x + 25, y + FONT_SIZES.set_speed - 7 + 4),
      FONT_SIZES.max_speed,
      0,
      max_color,
    )

  def _draw_current_speed(self, rect: rl.Rectangle) -> None:
    """Draw the current vehicle speed and unit."""
    speed_text = str(round(self.speed))
    speed_text_size = measure_text_cached(self._font_bold, speed_text, FONT_SIZES.current_speed)
    speed_pos = rl.Vector2(rect.x + rect.width / 2 - speed_text_size.x / 2, 180 - speed_text_size.y / 2)
    rl.draw_text_ex(self._font_bold, speed_text, speed_pos, FONT_SIZES.current_speed, 0, COLORS.WHITE)

    unit_text = tr("km/h") if ui_state.is_metric else tr("mph")
    unit_text_size = measure_text_cached(self._font_medium, unit_text, FONT_SIZES.speed_unit)
    unit_pos = rl.Vector2(rect.x + rect.width / 2 - unit_text_size.x / 2, 290 - unit_text_size.y / 2)
    rl.draw_text_ex(self._font_medium, unit_text, unit_pos, FONT_SIZES.speed_unit, 0, COLORS.WHITE_TRANSLUCENT)
