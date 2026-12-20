# DogPilot: temperatures that stop updating are treated as unknown (hardwared DPThermalCache, dp_thermal_failsafe).
#
# Contract: the thermal cache reads the zones on its own thread, so a stuck sysfs read can't stop deviceState. If no
# full read completes for DP_THERMAL_STALE_S, hardwared publishes at least ThermalStatus.overheated (no engaging, soft
# disable, fan at 100%) instead of the last temperatures forever; when reads come back the age resets.

import threading
import time
import unittest
from dataclasses import dataclass
from unittest import mock

from openpilot.cereal import log
from openpilot.system.hardware import hardwared
from openpilot.system.hardware.hardwared import DP_THERMAL_STALE_S, DPThermalCache, dp_thermal_failsafe

ThermalStatus = log.DeviceState.ThermalStatus


class _Zone:
  def __init__(self, name, temp=45.0):
    self.name, self.temp = name, temp
    self.hang = threading.Event()   # set: the next read blocks until release is set
    self.release = threading.Event()

  def read(self):
    if self.hang.is_set():
      self.release.wait()
    return self.temp


@dataclass
class _Config:
  cpu: list
  memory: _Zone


class TestDogPilotThermalFailsafe(unittest.TestCase):
  def test_fresh_temperatures_unchanged(self):
    for status in (ThermalStatus.ok, ThermalStatus.overheated, ThermalStatus.critical):
      with self.subTest(status=status):
        self.assertEqual(dp_thermal_failsafe(status, 0.0), status)
        self.assertEqual(dp_thermal_failsafe(status, DP_THERMAL_STALE_S), status)

  def test_stale_temperatures_are_at_least_overheated(self):
    self.assertEqual(dp_thermal_failsafe(ThermalStatus.ok, DP_THERMAL_STALE_S + 0.1), ThermalStatus.overheated)
    self.assertEqual(dp_thermal_failsafe(ThermalStatus.overheated, DP_THERMAL_STALE_S + 0.1), ThermalStatus.overheated)
    self.assertEqual(dp_thermal_failsafe(ThermalStatus.critical, DP_THERMAL_STALE_S + 0.1), ThermalStatus.critical)

  def test_threshold_covers_the_stalls_seen_on_the_road(self):
    self.assertGreaterEqual(DP_THERMAL_STALE_S, 20.0)   # road stalls were 5-20 s and must not trip it


class TestDogPilotThermalCacheAge(unittest.TestCase):
  def test_age_grows_while_a_read_hangs_and_resets_after(self):
    stuck = _Zone("cpu1")
    cache = DPThermalCache(_Config(cpu=[_Zone("cpu0"), stuck], memory=_Zone("ddr")))
    self.assertEqual(cache.get()["cpuTempC"], [45.0, 45.0])
    end = threading.Event()
    with mock.patch.object(hardwared, "DT_HW", 0.01):
      stuck.hang.set()
      t = threading.Thread(target=cache.run, args=(end,), daemon=True)
      t.start()
      time.sleep(0.3)
      age_stuck = cache.age()
      self.assertGreater(age_stuck, 0.25)          # nothing completed while the read hung
      self.assertEqual(cache.get()["cpuTempC"], [45.0, 45.0])   # get() itself never blocks
      stuck.hang.clear()
      stuck.temp = 60.0
      stuck.release.set()
      deadline = time.monotonic() + 2.0
      while cache.get()["cpuTempC"][1] != 60.0 and time.monotonic() < deadline:
        time.sleep(0.01)
      end.set()
      t.join(1.0)
    self.assertEqual(cache.get()["cpuTempC"], [45.0, 60.0])
    self.assertLess(cache.age(), 0.25)
    vals, read_at = cache.snapshot()                              # values and their read time, taken together
    self.assertEqual(vals["cpuTempC"], [45.0, 60.0])
    self.assertAlmostEqual(time.monotonic() - read_at, cache.age(), delta=0.05)


if __name__ == "__main__":
  unittest.main()
