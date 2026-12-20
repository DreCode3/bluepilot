"""DogPilot: lateral camera offset applied in the model frame (used by modeld.py)."""
import math

import numpy as np


def dp_shift_model_warp(warp, model_intrinsics, height, offset):
  """DogPilot: shift the model's view sideways by `offset` m (+ = model centre moves left, like sunnypilot's
  CameraOffset). Applied in the level, calibrated model frame, so on a flat road the shift is the same at
  every distance. (sunnypilot's helper shears in camera pixels around the principal point, which with a
  pitched camera shifts near road more than far road -- partly a yaw change, not a pure offset.)
  Model pixel (u, v) of ground point (x, y): u = fx*y/x + cx, v = fy*h/x + cy  ->  shift u by fx*offset/x.
  """
  fx, fy, cy = model_intrinsics[0, 0], model_intrinsics[1, 1], model_intrinsics[1, 2]
  k = fx * offset / (fy * height)
  shear = np.array([[1.0, k, -k * cy], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]], dtype=np.float32)
  return (warp @ shear).astype(np.float32)


# DogPilot: camera offset by speed (param DogPilotOffsetBySpeed, off; DogPilotCameraOffsetLow, m). With no offset the
# car sits left at every speed, but more on the highway (-0.16 to -0.22 m at 60-90 mph) than in town (-0.08 to -0.11 m
# at 20-60 mph), and a static offset moves it the full amount at every speed. So one value can't centre both: -0.15
# left town straights 0.04-0.07 m right and, at 30-40 mph, pushed right curves 0.15 m further inside (inside +0.22 /
# +0.27 m right / left with no offset; +0.37 / +0.09 with -0.15). With this on, CameraOffset applies from 65 mph and
# DogPilotCameraOffsetLow up to 50 mph, blended in between (the left bias grows from ~60 mph).
DP_OFFSET_BLEND_MS = (50.0 * 0.44704, 65.0 * 0.44704)


def dp_offset_for_speed(high, low, by_speed, v_ego):
  """Camera offset target (m, + = car moves left) for this speed."""
  if not by_speed:
    return high
  w = min(max((v_ego - DP_OFFSET_BLEND_MS[0]) / (DP_OFFSET_BLEND_MS[1] - DP_OFFSET_BLEND_MS[0]), 0.0), 1.0)
  return low + (high - low) * w


# DogPilot: curve centering. In curves the driving model plans a line toward the inside of the curve, roughly
# 0.3 m per m/s^2 of lateral acceleration, and the car follows it. Shifting the model's view toward the outside
# (the same shift as CameraOffset) makes the model's own planner aim closer to the lane centre. Curvature comes
# from the previous frame's lane lines; a uniform sideways shift doesn't change it, so this is feed-forward.
DP_CURVE_X_IDX = (8, 10, 12, 14)        # lane-line samples used for the curvature fit: x = 12, 18.75, 27, 36.75 m
DP_CURVE_M_PER_MS2 = 0.20               # outward shift per m/s^2 above the deadband, at strength 1.0
DP_CURVE_DEADBAND_MS2 = 0.25            # no shift on straights and very gentle curves
DP_CURVE_MAX_M = 0.35                   # hard cap on the curve shift, any strength
DP_CURVE_RATE_MS = 0.20                 # max change of the shift, m per second
DP_CURVE_TAU_S = 0.30                   # smoothing of the target
DP_CURVE_V_MIN, DP_CURVE_V_FULL = 9.0, 13.0  # m/s: off below ~20 mph, full above ~29 mph
# Fade the shift out only in extreme curves. It used to fade from 1.8 m/s^2 because the car ran short of
# steering there, but the tight-curve boost now covers that, and removing the outward shift at the entry of a
# 2.4-2.8 m/s^2 highway curve made the car swing 0.5-0.95 m inside (the model also reacts to the shift moving).
DP_CURVE_FADE_MS2 = (3.0, 3.8)
# The fade must not flicker: the measured curvature wobbles inside the 1.8-2.5 band and the model reacts to the
# shift moving (Oct 25 ramp: shift jumped between -0.28 and 0 m every ~3 s). The fade rises quickly, holds while
# the curve is still tight (above DP_CURVE_FADE_HOLD_MS2), and releases quickly once it has eased off.
DP_CURVE_FADE_RISE_PER_S = 2.0
DP_CURVE_FADE_HOLD_MS2 = 1.5
DP_CURVE_FADE_HOLD_FALL_PER_S = 0.08
DP_CURVE_FADE_FALL_PER_S = 1.0
# Wide-lane cap (param DogPilotCurveWideCap): in long moderate curves the shift sits at the 0.35 m cap and the car
# can still drift 0.5-0.8 m in. With this on, the cap follows the lane width the model sees (line centre to line
# centre; 3.26-3.40 m on Oct 25 interstates): half the room beside a 2.0 m-wide car, minus a 0.20 m margin, between
# 0.20 and 0.50 m. 3.4 m allows 0.50 m, 3.26 m 0.43 m, 3.1 m 0.35 m (as today), 3.0 m 0.30 m. It bounds the view
# shift; the car itself moves only 30-75% of it and still sits slightly inside in curves.
DP_CURVE_CAR_WIDTH_M = 2.0
DP_CURVE_LINE_MARGIN_M = 0.20
DP_CURVE_WIDE_CAP_RANGE = (0.20, 0.50)
DP_CURVE_WIDTH_TAU_S = 1.0


def dp_lane_curvature(left_y, right_y, x_idxs):
  """Curvature (1/m, + = curving right in the device frame) of the lane centre from lane-line y at model x samples."""
  xs = np.asarray(x_idxs, dtype=np.float64)
  centre = (np.asarray(left_y, dtype=np.float64) + np.asarray(right_y, dtype=np.float64)) / 2.0
  a = np.stack([np.ones_like(xs), xs, xs * xs], axis=1)
  return float(2.0 * np.linalg.lstsq(a, centre, rcond=None)[0][2])


class DPCurveCentering:
  """Sideways shift (m, + = car moves left, like CameraOffset) toward the outside of the curve ahead."""

  def __init__(self, x_samples, dt=0.05):
    self._k_row = self._fit_row(x_samples, DP_CURVE_X_IDX)        # curvature = k_row . centre_y
    self.dt = dt
    self.wide_cap = False
    self.width = None         # smoothed lane width (m) for the wide-lane cap
    self.tight = 0.0          # held fade level, 0..1 (see DP_CURVE_FADE_*)
    self.target = 0.0
    self.offset = 0.0
    self.k = None             # last lane-centre curvature ahead (1/m), None when unusable (read by DPOffsetCurveFade)

  @staticmethod
  def _fit_row(x_samples, x_idx):
    xs = np.asarray(x_samples, dtype=np.float64)[list(x_idx)]
    a = np.stack([np.ones_like(xs), xs, xs * xs], axis=1)
    return 2.0 * np.linalg.pinv(a)[2]

  def _curvature(self, left_y, right_y, left_prob, right_prob):
    """Lane-centre curvature ahead (1/m, + = right), or None when the lane lines aren't usable."""
    left_y, right_y = np.asarray(left_y), np.asarray(right_y)
    width = float(right_y[0] - left_y[0])
    if left_prob < 0.5 or right_prob < 0.5 or not 2.6 < width < 4.6:
      return None
    idx = list(DP_CURVE_X_IDX)
    k = float(self._k_row @ ((left_y[idx] + right_y[idx]) / 2.0))
    return k

  @staticmethod
  def _tight(a_lat):
    return min(max((a_lat - DP_CURVE_FADE_MS2[0]) / (DP_CURVE_FADE_MS2[1] - DP_CURVE_FADE_MS2[0]), 0.0), 1.0)

  def cap(self):
    """Largest shift allowed now: DP_CURVE_MAX_M, or with the wide-lane cap on, from the smoothed lane width."""
    if not self.wide_cap or self.width is None:
      return DP_CURVE_MAX_M
    room = (self.width - DP_CURVE_CAR_WIDTH_M) / 2.0 - DP_CURVE_LINE_MARGIN_M
    return min(max(room, DP_CURVE_WIDE_CAP_RANGE[0]), DP_CURVE_WIDE_CAP_RANGE[1])

  def target_for(self, left_y, right_y, left_prob, right_prob, v_ego, strength, tight=None):
    """Shift for this frame. tight: held fade level (update() passes it); None = this frame's own."""
    k = self._curvature(left_y, right_y, left_prob, right_prob)
    if strength <= 0.0 or k is None:
      return 0.0
    a_lat = abs(k) * v_ego * v_ego
    fade = min(max((v_ego - DP_CURVE_V_MIN) / (DP_CURVE_V_FULL - DP_CURVE_V_MIN), 0.0), 1.0)
    tight = self._tight(a_lat) if tight is None else tight
    shift = min(self.cap(), strength * DP_CURVE_M_PER_MS2 * max(a_lat - DP_CURVE_DEADBAND_MS2, 0.0)) * fade * (1.0 - tight)
    # right curve (k > 0): inside is right, so move the car left (+)
    return shift if k > 0 else -shift

  def update(self, left_y, right_y, left_prob, right_prob, v_ego, strength, active, hold=False):
    """hold: keep the current shift unchanged (during a lane change). The model reacts to the shift moving
    (~1 m/s^2 of steering per m/s of shift change), so releasing it mid lane change nudged the lane change."""
    if hold and active:
      return self.offset
    k = self._curvature(left_y, right_y, left_prob, right_prob) if active else None
    self.k = k
    if k is not None:   # usable lane lines: track the lane width for the wide-lane cap
      w = float(np.asarray(right_y)[0] - np.asarray(left_y)[0])
      self.width = w if self.width is None else self.width + (w - self.width) * min(1.0, self.dt / DP_CURVE_WIDTH_TAU_S)
    a_lat = abs(k) * v_ego * v_ego if k is not None else 0.0
    tight_now = self._tight(a_lat)
    if tight_now >= self.tight:
      self.tight = min(tight_now, self.tight + DP_CURVE_FADE_RISE_PER_S * self.dt)
    else:
      fall = DP_CURVE_FADE_HOLD_FALL_PER_S if a_lat > DP_CURVE_FADE_HOLD_MS2 else DP_CURVE_FADE_FALL_PER_S
      self.tight = max(tight_now, self.tight - fall * self.dt)
    raw = self.target_for(left_y, right_y, left_prob, right_prob, v_ego, strength, self.tight) if active else 0.0
    self.target += (raw - self.target) * min(1.0, self.dt / DP_CURVE_TAU_S)
    if raw == 0.0 and abs(self.target) < 1e-4:
      self.target = 0.0
    step = DP_CURVE_RATE_MS * self.dt
    self.offset += min(max(self.target - self.offset, -step), step)
    return self.offset


# DogPilot: camera offset faded in curves (param DogPilotOffsetCurveFade, 0..1, 0 = off). The static offset is there to
# centre the car on straights, but in curves it points inward on one side and outward on the other: a rightward offset
# pushes right curves inside (town cutting) and stacks with curve centering's outward shift in left curves (0.44 m
# outward vs 0.04 m in right curves at -0.20). With F set, the static offset is scaled by (1 - F * level) where level
# follows the curve ahead (same lane-centre curvature as curve centering): 0 below 0.4 m/s^2, 1 above 0.9. It rises at
# most 1/s, and only falls once the road has been under 0.4 m/s^2 for 1.5 s, then at 0.25/s, so it holds through the
# 2-4 s gap of an S-bend instead of bouncing (the offset points the same way in both curves). Held during lane changes
# and while the lane lines are unusable; released below 20 mph or with lateral off. The change still goes through
# modeld's 2 s offset ease. Screened on logs and the Mac video replay (town -0.12, F 0.6): town curves and S-bends
# within 0.01 m/s^2 of today, highway left curves 0.05 m/s^2 more inward, right curves 0.05 more outward.
DP_FADE_ACC_MS2 = (0.4, 0.9)
DP_FADE_RISE_PER_S = 1.0
DP_FADE_HOLD_S = 1.5
DP_FADE_FALL_PER_S = 0.25
DP_FADE_V_MIN = 9.0


class DPOffsetCurveFade:
  """How much of the static camera offset to fade out now: 0 on straights, 1 in curves (see DP_FADE_*)."""

  def __init__(self, dt=0.05):
    self.dt = dt
    self.level = 0.0
    self.below_s = 0.0

  def update(self, k, v_ego, active, hold=False):
    """k: DPCurveCentering.k from this frame (None when the lane lines aren't usable)."""
    if hold and active:
      return self.level
    if not active or v_ego < DP_FADE_V_MIN:
      self.below_s = 0.0
      self.level = max(0.0, self.level - DP_FADE_FALL_PER_S * self.dt)
      return self.level
    if k is None:
      return self.level
    a_lat = abs(k) * v_ego * v_ego
    target = min(max((a_lat - DP_FADE_ACC_MS2[0]) / (DP_FADE_ACC_MS2[1] - DP_FADE_ACC_MS2[0]), 0.0), 1.0)
    self.below_s = self.below_s + self.dt if a_lat < DP_FADE_ACC_MS2[0] else 0.0
    if target >= self.level:
      self.level = min(target, self.level + DP_FADE_RISE_PER_S * self.dt)
    elif self.below_s >= DP_FADE_HOLD_S:
      self.level = max(target, self.level - DP_FADE_FALL_PER_S * self.dt)
    return self.level


def dp_faded_offset(offset, fade, level):
  """Static offset with the curve fade applied (fade 0 = off -> unchanged)."""
  if fade <= 0.0:
    return offset
  return offset * (1.0 - min(fade, 1.0) * level)


DP_OFFSET_EASE = 0.025     # per frame toward the target: ~2 s at 20 Hz (as in modeld.py)
DP_OFFSET_MAX_M = 0.35     # CameraOffset and DogPilotCameraOffsetLow are clamped to +-this
DP_HEIGHT_DEFAULT_M = 1.22   # camera height when calibration has none (as sunnypilot's helper)
DP_HEIGHT_RANGE_M = (0.5, 3.0)  # a calibrated height outside this is not used


def dp_valid_offset(value):
  """An offset param as metres, or None when it can't be one: not a number, or outside +-0.35 m (older sunnypilot
  stored whole centimetres, so -16 means -0.16 m, not the -0.35 m clamping would give). sunnypilot's own
  CameraOffsetHelper.load_offset resets those to 0 the same way."""
  try:
    v = float(value)
  except (TypeError, ValueError):
    return None
  if not math.isfinite(v) or abs(v) > DP_OFFSET_MAX_M + 1e-6:
    return None
  return v


def dp_read_offset(params, key):
  """An offset param in metres. A value that can't be one (see dp_valid_offset) is reset to 0 in params, as
  sunnypilot's CameraOffsetHelper does, rather than clamped."""
  v = dp_valid_offset(params.get(key, return_default=True) or 0.0)
  if v is None:
    params.put(key, 0.0)
    return 0.0
  return v


class DPModelOverlay:
  """DogPilot's model-side settings: CameraOffset with offset by speed and the curve fade, and curve centering. Both
  model runners use it (selfdrive/modeld for the stock model, sunnypilot/modeld_v2 for every model picked from the list
  and every JetLink big model) through three calls: read_settings() every 60 frames, transforms() every frame,
  after_output() after each model output. In modeld_v2 it replaces sunnypilot's CameraOffsetHelper, so CameraOffset is
  applied once."""

  def __init__(self, x_samples, dt=0.05, runner="modeld_v2"):
    self.runner = runner       # logged in the settings line: which model runner wrote it
    self.curve = DPCurveCentering(x_samples, dt)
    self.fade = DPOffsetCurveFade(dt)
    self.high, self.low, self.by_speed = 0.0, 0.0, False
    self.fade_amount = 0.0
    self.strength = 0.0
    self.offset = 0.0          # eased static offset now (m, + = car moves left)
    self.height = 1.22
    self.settings_last = None
    self.started = False       # True once the eased offset was set from the first settings read

  def read_settings(self, params, lat_delay):
    """Read the params. Returns the dogpilot_settings log fields when they changed since the last call, else None."""
    def f(key, default):
      return float(params.get(key, return_default=True) or default)

    s = (dp_read_offset(params, "CameraOffset"), f("DogPilotCurveCentering", 0.0), bool(params.get_bool("DogPilotCurveWideCap")),
         f("DogPilotMidSpeedFactor", 0.0), bool(params.get_bool("LagdToggle")), round(float(lat_delay), 2),
         bool(params.get_bool("DogPilotOffsetBySpeed")), dp_read_offset(params, "DogPilotCameraOffsetLow"), f("DogPilotLookAhead", 0.0),
         f("DogPilotOffsetCurveFade", 0.0), f("DogPilotExitGainHold", 0.0), f("DogPilotCurveBoost", 1.0))
    self.high = max(-DP_OFFSET_MAX_M, min(DP_OFFSET_MAX_M, s[0]))
    self.by_speed = s[6]
    self.low = max(-DP_OFFSET_MAX_M, min(DP_OFFSET_MAX_M, s[7]))
    self.fade_amount = max(0.0, min(1.0, s[9]))
    self.strength = max(0.0, min(2.0, s[1]))
    self.curve.wide_cap = s[2]
    if s == self.settings_last:
      return None
    self.settings_last = s
    # the same fields as modeld.py's line (removed features logged as off), plus which runner wrote it
    return {"camera_offset": s[0], "low_speed_lead": False, "curve_centering": s[1], "curve_fade": True,
            "curve_early": False, "curve_hold": True, "curve_lc_hold": True, "curve_fade_from": DP_CURVE_FADE_MS2[0],
            "curve_wide_cap": s[2], "mid_speed_factor": s[3], "live_delay": s[4], "lat_delay": s[5],
            "plan_smooth": False, "give_room": 0.0, "offset_by_speed": s[6], "offset_low": s[7], "look_ahead": s[8],
            "offset_curve_fade": s[9], "exit_gain_hold": s[10], "curve_boost": s[11], "runner": self.runner}

  def set_height(self, calib):
    """extrinsicsCalibration message: camera height for the shift. A height that can't be one (calibrationd keeps any
    finite cached value, 0 included) gives 1.22 m, so the shift can't divide by zero and feed the model NaNs."""
    h = float(calib.height[0]) if len(calib.height) else DP_HEIGHT_DEFAULT_M
    self.height = h if math.isfinite(h) and DP_HEIGHT_RANGE_M[0] <= h <= DP_HEIGHT_RANGE_M[1] else DP_HEIGHT_DEFAULT_M

  def transforms(self, base_main, base_extra, main_intrinsics, extra_intrinsics, v_ego):
    """Ease the static offset toward this speed's (faded) target; return the two warps shifted by it plus the curve
    shift. Model intrinsics: medmodel for the main warp, sbigmodel for the extra (wide) one."""
    target = dp_faded_offset(dp_offset_for_speed(self.high, self.low, self.by_speed, v_ego), self.fade_amount,
                             self.fade.level)
    if self.settings_last is not None and not self.started:
      self.offset = target  # the first offset after the settings are read applies at once, as sunnypilot's helper does
      self.started = True
    self.offset += DP_OFFSET_EASE * (target - self.offset)
    total = self.offset + self.curve.offset
    if abs(total) <= 1e-4:
      return base_main, base_extra
    return (dp_shift_model_warp(base_main, main_intrinsics, self.height, total),
            dp_shift_model_warp(base_extra, extra_intrinsics, self.height, total))

  def after_output(self, lane_lines, lane_line_probs, v_ego, lat_active, lane_change):
    """lane_lines: model_output['lane_lines'][0, :, :, 0]; lane_line_probs: model_output['lane_lines_prob'][0, 1::2].
    Updates curve centering, then the offset fade from the curvature it found."""
    try:
      self.curve.update(lane_lines[1], lane_lines[2], float(lane_line_probs[1]), float(lane_line_probs[2]), v_ego,
                        self.strength, lat_active, hold=lane_change)
    except Exception:
      self.curve.offset = self.curve.target = 0.0
      self.curve.k = None
      raise
    finally:
      self.fade.update(self.curve.k, v_ego, lat_active, hold=lane_change)
