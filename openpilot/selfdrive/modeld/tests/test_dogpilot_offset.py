# DogPilot: the camera offset must shift what the model sees sideways by the same amount at every distance,
# in the documented direction (+ = model centre moves left, so the car moves left), and be exact identity at 0.
import unittest

import numpy as np

from openpilot.common.transformations.camera import DEVICE_CAMERAS, view_frame_from_device_frame
from openpilot.common.transformations.model import get_warp_matrix, medmodel_intrinsics, sbigmodel_intrinsics
from openpilot.common.transformations.orientation import rot_from_euler
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.selfdrive.modeld.dogpilot_offset import (DP_CURVE_FADE_MS2, DP_CURVE_MAX_M, DP_CURVE_RATE_MS, DPCurveCentering,
                                                        DPOffsetCurveFade, dp_faded_offset, dp_offset_for_speed,
                                                        dp_shift_model_warp, dp_valid_offset, DPModelOverlay)

H = 1.40
RPY = np.radians([0.0, 2.5, -2.9])  # a pitched, yawed mount, like the car this was written for


def world_shift_seen(cam_intrinsics, model_intrinsics, big, offset, x, y):
  """Lateral offset (m) between the ground point a model pixel sees with and without the shift."""
  rot = view_frame_from_device_frame @ rot_from_euler(RPY)
  q = cam_intrinsics @ (rot @ np.array([x, y, H]))
  cam = q / q[2]
  warp = get_warp_matrix(RPY, cam_intrinsics, big)
  m = np.linalg.inv(warp) @ cam
  c2 = dp_shift_model_warp(warp, model_intrinsics, H, offset) @ (m / m[2])
  d = rot.T @ (np.linalg.inv(cam_intrinsics) @ (c2 / c2[2]))
  return d[1] * H / d[2] - y


class TestDogPilotOffset(unittest.TestCase):
  def setUp(self):
    self.dc = next(v for k, v in DEVICE_CAMERAS.items() if k[0] == "mici")

  def test_uniform_shift_both_cameras(self):
    for cam, model_k, big in ((self.dc.narrow_road.intrinsics, medmodel_intrinsics, False),
                              (self.dc.wide_road.intrinsics, sbigmodel_intrinsics, True)):
      for offset in (-0.15, 0.2):
        for x, y in ((8.0, 0.0), (20.0, 1.8), (60.0, -1.8)):
          self.assertAlmostEqual(world_shift_seen(cam, model_k, big, offset, x, y), offset, places=3)

  def test_zero_offset_is_identity(self):
    warp = get_warp_matrix(RPY, self.dc.narrow_road.intrinsics, False).astype(np.float32)
    self.assertTrue(np.array_equal(dp_shift_model_warp(warp, medmodel_intrinsics, H, 0.0), warp))



def lanes(k, shift=0.0, half_width=1.8):
  """Lane lines (y, + = right) of a lane curving with curvature k, car shifted `shift` m from its centre."""
  x = np.array(ModelConstants.X_IDXS)
  centre = 0.5 * k * x * x - shift
  return centre - half_width, centre + half_width


class TestDogPilotCurveCentering(unittest.TestCase):
  def settle(self, cc, k, v, strength=1.0, active=True, s=10.0, shift=0.0):
    left, right = lanes(k, shift)
    for _ in range(int(s / cc.dt)):
      cc.update(left, right, 0.9, 0.9, v, strength, active)
    return cc.offset

  def test_moves_toward_outside(self):
    # right curve (k > 0): car moves left (+); left curve: right (-)
    self.assertGreater(self.settle(DPCurveCentering(ModelConstants.X_IDXS), 0.0015, 30.0), 0.1)
    self.assertLess(self.settle(DPCurveCentering(ModelConstants.X_IDXS), -0.0015, 30.0), -0.1)

  def test_size(self):
    # 0.0015 1/m at 30 m/s = 1.35 m/s^2 -> 0.2 * (1.35 - 0.25) = 0.22 m
    self.assertAlmostEqual(self.settle(DPCurveCentering(ModelConstants.X_IDXS), 0.0015, 30.0), 0.22, places=2)

  def test_unchanged_by_the_shift_itself(self):
    # a uniform sideways shift of the view must not change the curvature it measures (no feedback loop)
    a = DPCurveCentering(ModelConstants.X_IDXS)
    l0, r0 = lanes(0.002, 0.0)
    l1, r1 = lanes(0.002, 0.3)
    self.assertAlmostEqual(a.target_for(l0, r0, 0.9, 0.9, 25.0, 1.0), a.target_for(l1, r1, 0.9, 0.9, 25.0, 1.0), places=6)

  def test_off_cases(self):
    for kw in ({"k": 0.0001, "v": 30.0}, {"k": 0.002, "v": 30.0, "strength": 0.0}, {"k": 0.002, "v": 8.0},
               {"k": 0.002, "v": 30.0, "active": False}):
      self.assertEqual(self.settle(DPCurveCentering(ModelConstants.X_IDXS), **kw), 0.0, kw)
    left, right = lanes(0.002)
    self.assertEqual(DPCurveCentering(ModelConstants.X_IDXS).target_for(left, right, 0.3, 0.9, 30.0, 1.0), 0.0)

  def test_fades_out_in_very_tight_curves(self):
    v = 30.0
    f0, f1 = DP_CURVE_FADE_MS2
    mid = (f0 + f1) / 2
    full = self.settle(DPCurveCentering(ModelConstants.X_IDXS), (f0 - 0.1) / v ** 2, v)
    half = self.settle(DPCurveCentering(ModelConstants.X_IDXS), mid / v ** 2, v)
    self.assertGreater(full, 0.25)
    self.assertAlmostEqual(half, 0.5 * min(DP_CURVE_MAX_M, 0.2 * (mid - 0.25)), places=3)
    self.assertEqual(self.settle(DPCurveCentering(ModelConstants.X_IDXS), (f1 + 0.1) / v ** 2, v), 0.0)

  def test_keeps_the_shift_in_tight_highway_curves(self):
    # Oct 25: 2.4-2.8 m/s^2 highway curves; the old 1.8-2.5 fade removed the shift at entry and the car cut 0.9 m
    v = 35.0
    self.assertAlmostEqual(self.settle(DPCurveCentering(ModelConstants.X_IDXS), 2.6 / v ** 2, v, strength=1.5), DP_CURVE_MAX_M, places=6)

  def test_cap_and_rate(self):
    cc = DPCurveCentering(ModelConstants.X_IDXS)
    self.assertAlmostEqual(self.settle(cc, 1.79 / 30.0 ** 2, 30.0, strength=2.0), DP_CURVE_MAX_M, places=6)
    cc = DPCurveCentering(ModelConstants.X_IDXS)
    left, right = lanes(1.79 / 30.0 ** 2)
    prev = 0.0
    for _ in range(100):
      off = cc.update(left, right, 0.9, 0.9, 30.0, 2.0, True)
      self.assertLessEqual(abs(off - prev), DP_CURVE_RATE_MS * cc.dt + 1e-12)
      prev = off
    # disengaging returns to 0 at the same rate
    self.assertEqual(self.settle(cc, 1.79 / 30.0 ** 2, 30.0, active=False, s=5.0), 0.0)


class TestDogPilotCurveCenteringFadeHold(unittest.TestCase):
  def test_holds_faded_through_the_ramp_pattern(self):
    # a curve wobbling in and out of the fade band (Oct 25 ramp pattern, shifted to the current band)
    v = 25.0
    f0, f1 = DP_CURVE_FADE_MS2
    cc = DPCurveCentering(ModelConstants.X_IDXS)
    for _ in range(40):
      cc.update(*lanes((f1 + 0.1) / v ** 2), 0.9, 0.9, v, 1.5, True)
    offs = []
    for _ in range(4):
      for a in (f0 + 0.2, f1 + 0.1):
        for _ in range(30):
          offs.append(cc.update(*lanes(a / v ** 2), 0.9, 0.9, v, 1.5, True))
    self.assertLess(max(abs(o) for o in offs), 0.06)   # was jumping between ~0 and ~0.28 m

  def test_returns_after_the_tight_curve(self):
    v = 30.0
    cc = DPCurveCentering(ModelConstants.X_IDXS)
    for _ in range(40):
      cc.update(*lanes((DP_CURVE_FADE_MS2[1] + 0.1) / v ** 2), 0.9, 0.9, v, 1.0, True)
    for _ in range(200):                               # 10 s of an ordinary 1.2 m/s^2 curve
      cc.update(*lanes(1.2 / v ** 2), 0.9, 0.9, v, 1.0, True)
    self.assertAlmostEqual(cc.offset, 0.2 * (1.2 - 0.25), places=2)


class TestDogPilotCurveCenteringLaneChangeHold(unittest.TestCase):
  def test_shift_holds_during_a_lane_change_then_resumes(self):
    v = 30.0
    cc = DPCurveCentering(ModelConstants.X_IDXS)
    for _ in range(100):
      cc.update(*lanes(1.3 / v ** 2), 0.9, 0.9, v, 1.0, True)
    before = cc.offset
    self.assertGreater(before, 0.15)
    for _ in range(100):                      # 5 s lane change onto a straight: shift must not move
      self.assertEqual(cc.update(*lanes(0.0), 0.9, 0.9, v, 1.0, True, hold=True), before)
    after = [cc.update(*lanes(0.0), 0.9, 0.9, v, 1.0, True) for _ in range(40)]
    self.assertLess(after[-1], before)          # releases normally once the lane change ends
    self.assertLessEqual(before - after[0], DP_CURVE_RATE_MS * cc.dt + 1e-12)

  def test_disengaging_still_releases_during_a_lane_change(self):
    cc = DPCurveCentering(ModelConstants.X_IDXS)
    for _ in range(100):
      cc.update(*lanes(1.3 / 900.0), 0.9, 0.9, 30.0, 1.0, True)
    before = cc.offset
    cc.update(*lanes(0.0), 0.9, 0.9, 30.0, 1.0, False, hold=True)
    self.assertLess(cc.offset, before)


def lanes_w(k, width):
  return lanes(k, half_width=width / 2)


class TestDogPilotCurveCenteringWideCap(unittest.TestCase):
  def settle(self, width, wide, a=2.5, v=30.0, s=10.0):
    cc = DPCurveCentering(ModelConstants.X_IDXS)
    cc.wide_cap = wide
    for _ in range(int(s / cc.dt)):
      cc.update(*lanes_w(a / v ** 2, width), 0.9, 0.9, v, 1.5, True)
    return cc.offset

  def test_off_keeps_the_fixed_cap(self):
    for width in (3.0, 3.7, 4.2):
      self.assertAlmostEqual(self.settle(width, False), DP_CURVE_MAX_M, places=6)

  def test_interstate_lane_allows_more(self):
    self.assertAlmostEqual(self.settle(3.4, True), 0.50, places=2)   # (3.4 - 2.0) / 2 - 0.20
    self.assertAlmostEqual(self.settle(3.26, True), 0.43, places=2)

  def test_narrower_lane_same_or_less_than_today(self):
    self.assertAlmostEqual(self.settle(3.1, True), 0.35, places=2)
    self.assertAlmostEqual(self.settle(3.0, True), 0.30, places=2)
    self.assertAlmostEqual(self.settle(2.7, True), 0.20, places=2)

  def test_never_above_the_ceiling(self):
    self.assertLessEqual(self.settle(4.5, True), 0.50 + 1e-9)


MPH = 0.44704


class TestDogPilotOffsetBySpeed(unittest.TestCase):
  def test_off_is_static(self):
    for mph in (10, 50, 57.5, 65, 80):
      self.assertEqual(dp_offset_for_speed(-0.20, -0.05, False, mph * MPH), -0.20)

  def test_schedule(self):
    self.assertAlmostEqual(dp_offset_for_speed(-0.20, -0.05, True, 0.0), -0.05)
    self.assertAlmostEqual(dp_offset_for_speed(-0.20, -0.05, True, 50 * MPH), -0.05)
    self.assertAlmostEqual(dp_offset_for_speed(-0.20, -0.05, True, 57.5 * MPH), -0.125)
    self.assertAlmostEqual(dp_offset_for_speed(-0.20, -0.05, True, 65 * MPH), -0.20)
    self.assertAlmostEqual(dp_offset_for_speed(-0.20, -0.05, True, 80 * MPH), -0.20)



class TestDogPilotOffsetCurveFade(unittest.TestCase):
  """Static camera offset faded in curves (DogPilotOffsetCurveFade): full on straights, (1 - F) of it in curves, held
  through short gaps (S-bends), lane changes and unusable lane lines, released after the road straightens."""
  V = 25.0

  def run_k(self, cc, fade, k, s, v=None, active=True, prob=0.9, hold=False):
    v = self.V if v is None else v
    left, right = lanes(k)
    out = []
    for _ in range(int(round(s / cc.dt))):
      cc.update(left, right, prob, prob, v, 1.5, active, hold=hold)
      out.append(fade.update(cc.k, v, active, hold=hold))
    return out

  def setUp(self):
    self.cc = DPCurveCentering(ModelConstants.X_IDXS)
    self.fade = DPOffsetCurveFade(self.cc.dt)

  def test_off_leaves_the_offset_alone(self):
    for level in (0.0, 0.5, 1.0):
      self.assertEqual(dp_faded_offset(-0.12, 0.0, level), -0.12)
    self.assertAlmostEqual(dp_faded_offset(-0.12, 0.6, 1.0), -0.048)
    self.assertAlmostEqual(dp_faded_offset(-0.20, 1.7, 1.0), 0.0)   # F clipped to 1

  def test_straight_keeps_the_full_offset(self):
    self.assertEqual(max(self.run_k(self.cc, self.fade, 0.0, 10.0)), 0.0)

  def test_gentle_curve_below_threshold(self):
    # 0.0005 1/m at 25 m/s = 0.31 m/s^2 < 0.4
    self.assertEqual(max(self.run_k(self.cc, self.fade, 0.0005, 10.0)), 0.0)

  def test_curve_fades_within_a_second(self):
    out = self.run_k(self.cc, self.fade, 0.002, 3.0)   # 1.25 m/s^2
    self.assertAlmostEqual(out[int(1.0 / self.cc.dt)], 1.0, places=6)
    self.assertEqual(self.cc.k is not None, True)

  def test_holds_then_releases_after_the_curve(self):
    self.run_k(self.cc, self.fade, 0.002, 3.0)
    out = self.run_k(self.cc, self.fade, 0.0, 8.0)
    self.assertEqual(out[int(1.4 / self.cc.dt)], 1.0)                        # still held at 1.4 s
    self.assertAlmostEqual(out[int(3.5 / self.cc.dt)], 0.5, delta=0.03)      # 1.5 s hold + 2 s at 0.25/s
    self.assertEqual(out[-1], 0.0)

  def test_holds_through_an_s_bend(self):
    self.run_k(self.cc, self.fade, 0.002, 3.0)
    gap = self.run_k(self.cc, self.fade, 0.0, 2.5)
    self.assertGreaterEqual(min(gap), 0.73)   # 1.5 s hold + 1 s at 0.25/s
    out = self.run_k(self.cc, self.fade, -0.002, 2.0)
    self.assertAlmostEqual(out[-1], 1.0)

  def test_held_during_a_lane_change_and_without_lines(self):
    self.run_k(self.cc, self.fade, 0.002, 3.0)
    self.assertEqual(min(self.run_k(self.cc, self.fade, 0.0, 4.0, hold=True)), 1.0)
    self.assertEqual(min(self.run_k(self.cc, self.fade, 0.0, 4.0, prob=0.2)), 1.0)

  def test_released_with_lateral_off_or_slow(self):
    self.run_k(self.cc, self.fade, 0.002, 3.0)
    out = self.run_k(self.cc, self.fade, 0.002, 2.0, active=False)
    self.assertAlmostEqual(out[-1], 0.5, delta=0.03)                          # falls at 0.25/s straight away
    fade = DPOffsetCurveFade(self.cc.dt)
    cc = DPCurveCentering(ModelConstants.X_IDXS)
    self.assertEqual(max(self.run_k(cc, fade, 0.02, 3.0, v=8.0)), 0.0)      # below 20 mph: never fades


if __name__ == "__main__":
  unittest.main()


class FakeParams:
  def __init__(self, **kv):
    self.kv = kv

  def get(self, key, return_default=False):
    return self.kv.get(key)

  def get_bool(self, key):
    return bool(self.kv.get(key, False))

  def put(self, key, value):
    self.kv[key] = value


class TestDogPilotModelOverlay(unittest.TestCase):
  """sunnypilot's runner (modeld_v2) gets DogPilot's model-side settings through DPModelOverlay."""
  P = {"CameraOffset": -0.25, "DogPilotOffsetBySpeed": True, "DogPilotCameraOffsetLow": 0.0,
       "DogPilotOffsetCurveFade": 0.6, "DogPilotCurveCentering": 1.0}

  def setUp(self):
    self.base_m = get_warp_matrix(RPY, next(v for k, v in DEVICE_CAMERAS.items() if k[0] == "mici").narrow_road.intrinsics)
    self.base_e = get_warp_matrix(RPY, next(v for k, v in DEVICE_CAMERAS.items() if k[0] == "mici").wide_road.intrinsics, True)

  def run_seq(self, ks, vs):
    """The overlay vs modeld.py's inline arithmetic on the same frames: (overlay warps, inline warps) per frame."""
    o = DPModelOverlay(ModelConstants.X_IDXS)
    o.read_settings(FakeParams(**self.P), 0.2)
    o.height = H
    cc, fade, off, out = DPCurveCentering(ModelConstants.X_IDXS), DPOffsetCurveFade(), None, []
    for k, v in zip(ks, vs, strict=True):
      wm, we = o.transforms(self.base_m, self.base_e, medmodel_intrinsics, sbigmodel_intrinsics, v)
      tgt = dp_faded_offset(dp_offset_for_speed(-0.25, 0.0, True, v), 0.6, fade.level)
      off = tgt if off is None else off   # the first frame after the settings read starts at the target
      off += 0.025 * (tgt - off)
      tot = off + cc.offset
      im = dp_shift_model_warp(self.base_m, medmodel_intrinsics, H, tot) if abs(tot) > 1e-4 else self.base_m
      ie = dp_shift_model_warp(self.base_e, sbigmodel_intrinsics, H, tot) if abs(tot) > 1e-4 else self.base_e
      out.append((wm, we, im, ie))
      left, right = lanes(k, 0.0)
      lines = np.stack([left - 3.5, left, right, right + 3.5])
      o.after_output(lines, np.array([0.9, 0.9, 0.9, 0.9]), v, True, False)
      cc.update(left, right, 0.9, 0.9, v, 1.0, True)
      fade.update(cc.k, v, True)
    return o, out

  def test_matches_modeld_inline(self):
    ks = np.concatenate([np.zeros(200), np.full(200, 0.002), np.zeros(200)])
    vs = np.concatenate([np.linspace(30.0, 15.0, 300), np.linspace(15.0, 33.0, 300)])
    _, out = self.run_seq(ks, vs)
    for wm, we, im, ie in out:
      np.testing.assert_allclose(wm, im, rtol=0, atol=1e-6)
      np.testing.assert_allclose(we, ie, rtol=0, atol=1e-6)

  def test_offset_by_speed_and_fade(self):
    o, _ = self.run_seq(np.zeros(400), np.full(400, 31.3))   # 70 mph straight: full CameraOffset
    self.assertAlmostEqual(o.offset, -0.25, places=3)
    o, _ = self.run_seq(np.zeros(400), np.full(400, 13.4))   # 30 mph straight: town value 0
    self.assertAlmostEqual(o.offset, 0.0, places=3)
    o, _ = self.run_seq(np.full(400, 0.002), np.full(400, 31.3))   # 70 mph curve (2 m/s^2): faded by 0.6
    self.assertAlmostEqual(o.offset, -0.25 * 0.4, places=2)

  def test_settings_line_and_clamps(self):
    o = DPModelOverlay(ModelConstants.X_IDXS)
    line = o.read_settings(FakeParams(CameraOffset=-0.30, DogPilotCurveCentering=5.0), 0.234)
    self.assertEqual((line["camera_offset"], line["lat_delay"], line["runner"], line["low_speed_lead"]),
                     (-0.30, 0.23, "modeld_v2", False))
    self.assertEqual((o.high, o.strength), (-0.30, 2.0))
    self.assertIsNone(o.read_settings(FakeParams(CameraOffset=-0.30, DogPilotCurveCentering=5.0), 0.234))

  def test_out_of_range_offsets_are_reset_not_clamped(self):
    # older sunnypilot stored whole centimetres: -16 is -0.16 m, so it is reset to 0 (as sunnypilot's helper), not -0.35
    p = FakeParams(CameraOffset=-16.0, DogPilotCameraOffsetLow=float("nan"))
    o = DPModelOverlay(ModelConstants.X_IDXS)
    o.read_settings(p, 0.2)
    self.assertEqual((o.high, o.low), (0.0, 0.0))
    self.assertEqual((p.kv["CameraOffset"], p.kv["DogPilotCameraOffsetLow"]), (0.0, 0.0))
    self.assertEqual(dp_valid_offset(0.35), 0.35)
    self.assertIsNone(dp_valid_offset(0.36))
    self.assertIsNone(dp_valid_offset("x"))

  def test_first_offset_applies_at_once(self):
    o = DPModelOverlay(ModelConstants.X_IDXS)
    o.read_settings(FakeParams(CameraOffset=-0.16), 0.2)
    o.transforms(self.base_m, self.base_e, medmodel_intrinsics, sbigmodel_intrinsics, 30.0)
    self.assertAlmostEqual(o.offset, -0.16, places=6)

  def test_unusable_calibration_height_uses_default(self):
    class Calib:
      def __init__(self, h):
        self.height = h
    o = DPModelOverlay(ModelConstants.X_IDXS)
    for h, want in (([1.31], 1.31), ([0.0], 1.22), ([float("inf")], 1.22), ([], 1.22), ([7.0], 1.22)):
      o.set_height(Calib(h))
      self.assertAlmostEqual(o.height, want)
    o.read_settings(FakeParams(CameraOffset=-0.16), 0.2)
    o.set_height(Calib([0.0]))
    wm, we = o.transforms(self.base_m, self.base_e, medmodel_intrinsics, sbigmodel_intrinsics, 30.0)
    self.assertTrue(np.isfinite(wm).all() and np.isfinite(we).all())

  def test_both_runners_use_the_overlay(self):
    """Both runners go through DPModelOverlay, and sunnypilot's own offset helper is not also applied (a rebase that
    brings CameraOffsetHelper.update back into modeld_v2 would shift the view twice)."""
    import inspect
    from openpilot.selfdrive.modeld import modeld as stock
    from openpilot.sunnypilot.modeld_v2 import modeld as v2
    for mod in (stock, v2):
      src = inspect.getsource(mod)
      with self.subTest(runner=mod.__name__):
        for call in ("DPModelOverlay(", "dp.read_settings(", "dp.set_height(", "dp.transforms(", "dp.after_output("):
          self.assertEqual(src.count(call), 1, call)
        self.assertNotIn("CameraOffsetHelper", src.replace("replaces sunnypilot's CameraOffsetHelper", ""))

  def test_zero_settings_leave_the_warp_alone(self):
    o = DPModelOverlay(ModelConstants.X_IDXS)
    o.read_settings(FakeParams(), 0.2)
    wm, we = o.transforms(self.base_m, self.base_e, medmodel_intrinsics, sbigmodel_intrinsics, 30.0)
    self.assertIs(wm, self.base_m)
    self.assertIs(we, self.base_e)
