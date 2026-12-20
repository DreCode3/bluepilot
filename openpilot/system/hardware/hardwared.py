#!/usr/bin/env python3
import faulthandler
import fcntl
import os
import queue
import struct
import subprocess
import sys
import threading
import time
from collections import OrderedDict, namedtuple
from dataclasses import fields

import openpilot.cereal.messaging as messaging
from openpilot.cereal import log
from openpilot.cereal.services import SERVICE_LIST
from openpilot.common.utils import strip_deprecated_keys
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.common.params import Params
from openpilot.common.realtime import DT_HW
from openpilot.selfdrive.selfdrived.alertmanager import set_offroad_alert
from openpilot.common.hardware import HARDWARE, COMMA_HARDWARE
from openpilot.common.basedir import BASEDIR
from openpilot.common.git import get_short_branch
from openpilot.common.hardware.usb import CHESTNUT_FW_VERSION, CHESTNUT_USB_PRODUCT, get_usb_state, get_usb_topology, is_chestnut_usb_id, set_usb_state
from openpilot.common.linux import LinuxSystemStats
from openpilot.system.loggerd.config import get_available_percent
from openpilot.common.swaglog import cloudlog
from openpilot.sunnypilot.system.statsd import statlog
from openpilot.system.hardware.power_monitoring import PowerMonitoring
from openpilot.system.hardware.fan_controller import FanController
from openpilot.system.hardware.chestnut.monitoring import chestnut_state_thread
from openpilot.system.hardware.chestnut.status import ChestnutStatus
from openpilot.common.version import terms_version, training_version, get_build_metadata, terms_version_sp
# BluePilot: JetLink's host powers off with the comma, and its offroad alert; the Companion's full-power hold; the fan's
# least speed set with the slider under the fan icon
from openpilot.bluepilot.system.hardware.jetlink_shutdown import JetlinkShutdown
from openpilot.bluepilot.system.hardware import companion_power, fan_speed
# End BluePilot
from openpilot.common.bluepilot import is_bluepilot  # BluePilot: a DC charge OBD session holds the device offroad

ThermalStatus = log.DeviceState.ThermalStatus
NetworkType = log.DeviceState.NetworkType
NetworkStrength = log.DeviceState.NetworkStrength
TEMP_TAU = 5.   # 5s time constant
DISCONNECT_TIMEOUT = 5.  # wait 5 seconds before going offroad after disconnect so you get an alert
PANDA_STATES_TIMEOUT = round(1000 / SERVICE_LIST['pandaStates'].frequency * 1.5)  # 1.5x the expected pandaState frequency
ONROAD_CYCLE_TIME = 1  # seconds to wait offroad after requesting an onroad cycle

class Chestnut:
  # flash before going onroad, modeld ignores chestnut until the product string matches
  MAX_ATTEMPTS = 3
  RETRY_INTERVAL = 20.
  STARTUP_TIMEOUT = 30.

  def __init__(self):
    self.thread: threading.Thread | None = None
    self.attempts = 0
    self.last_attempt = 0.
    self.flashed = False
    self.mismatch = False

  @property
  def flashing(self) -> bool:
    return self.thread is not None and self.thread.is_alive() and time.monotonic() - self.last_attempt < self.STARTUP_TIMEOUT

  @property
  def failed(self) -> bool:
    return self.mismatch and self.attempts >= self.MAX_ATTEMPTS and self.thread is not None and not self.thread.is_alive() and not self.flashed

  def flash(self) -> None:
    ret = subprocess.run(["sudo", sys.executable, os.path.join(BASEDIR, "openpilot/system/hardware/chestnut/flash.py"), CHESTNUT_FW_VERSION],
                         stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, check=False)
    cloudlog.event("chestnut flash done", returncode=ret.returncode, output=ret.stdout[-1000:], error=ret.returncode != 0)
    self.flashed = ret.returncode == 0

  def update(self, offroad: bool, usb_state: list[dict]) -> None:
    self.mismatch = any(is_chestnut_usb_id(d["vendorId"], d["productId"], include_bootloader=True) and
                        d["product"] != CHESTNUT_USB_PRODUCT for d in usb_state)
    if not self.mismatch:
      self.flashed = False
      return

    if not offroad or self.flashed or self.attempts >= self.MAX_ATTEMPTS:
      return
    if self.thread is not None and self.thread.is_alive():
      return
    if self.attempts > 0 and time.monotonic() - self.last_attempt < self.RETRY_INTERVAL:
      return

    self.attempts += 1
    self.last_attempt = time.monotonic()
    cloudlog.warning(f"chestnut firmware out of date, flashing (attempt {self.attempts})")
    self.thread = threading.Thread(target=self.flash, daemon=True)
    self.thread.start()


ThermalBand = namedtuple("ThermalBand", ['min_temp', 'max_temp'])
HardwareState = namedtuple("HardwareState", ['network_type', 'network_info', 'network_strength', 'network_stats',
                                             'network_metered', 'modem_temps', 'usb_state'])

# List of thermal bands. We will stay within this region as long as we are within the bounds.
# When exiting the bounds, we'll jump to the lower or higher band. Bands are ordered in the dict.
if HARDWARE.get_device_type() == "mici":
  THERMAL_BANDS = OrderedDict({
    ThermalStatus.ok: ThermalBand(None, 100.0),
    ThermalStatus.overheated: ThermalBand(92.0, 107.),
    ThermalStatus.critical: ThermalBand(98.0, None),
  })
else:
  THERMAL_BANDS = OrderedDict({
    ThermalStatus.ok: ThermalBand(None, 96.0),
    ThermalStatus.overheated: ThermalBand(88.0, 107.),
    ThermalStatus.critical: ThermalBand(94.0, None),
  })

# Override to highest thermal band when offroad and above this temp
OFFROAD_DANGER_TEMP = 85 if HARDWARE.get_device_type() == "mici" else 75

prev_offroad_states: dict[str, tuple[bool, str | None]] = {}



def set_offroad_alert_if_changed(offroad_alert: str, show_alert: bool, extra_text: str | None=None):
  if prev_offroad_states.get(offroad_alert, None) == (show_alert, extra_text):
    return
  prev_offroad_states[offroad_alert] = (show_alert, extra_text)
  set_offroad_alert(offroad_alert, show_alert, extra_text)

def touch_thread(end_event):
  count = 0

  pm = messaging.PubMaster(["touch"])

  event_format = "llHHi"
  event_size = struct.calcsize(event_format)
  event_frame = []

  with open("/dev/input/by-path/platform-894000.i2c-event", "rb") as event_file:
    fcntl.fcntl(event_file, fcntl.F_SETFL, os.O_NONBLOCK)
    while not end_event.is_set():
      if (count % int(1. / DT_HW)) == 0:
        event = event_file.read(event_size)
        if event:
          (sec, usec, etype, code, value) = struct.unpack(event_format, event)
          if etype != 0 or code != 0 or value != 0:
            touch = log.Touch.new_message()
            touch.sec = sec
            touch.usec = usec
            touch.type = etype
            touch.code = code
            touch.value = value
            event_frame.append(touch)
          else: # end of frame, push new log
            msg = messaging.new_message('touch', len(event_frame), valid=True)
            msg.touch = event_frame
            pm.send('touch', msg)
            event_frame = []
          continue

      count += 1
      time.sleep(DT_HW)


# DogPilot: stall diagnostics. A >3 s gap in the main loop dumps every thread's Python stack to this file
# (faulthandler's watchdog runs in C, so it works even if a stuck call holds the GIL), and slow queries in
# hw_state_thread are logged by name. No behaviour change.
DP_STALL_FILE = "/data/log/dogpilot_hardwared_stall.txt"
DP_STALL_DUMP_S = 3.0
DP_SLOW_CALL_S = 1.0
# DogPilot: no full thermal read for this long means the temperatures are unknown (a zone read that never returns).
# Road stalls seen so far were 5-20 s; the deviceState keep-alive also gives up at 30 s.
DP_THERMAL_STALE_S = 30.0


def _dp_open_stall_file():
  try:
    if os.path.exists(DP_STALL_FILE) and os.path.getsize(DP_STALL_FILE) > 1_000_000:
      os.replace(DP_STALL_FILE, DP_STALL_FILE + ".old")
    return open(DP_STALL_FILE, "a")
  except Exception:
    cloudlog.exception("dogpilot: cannot open hardwared stall file")
    return None


def _dp_timed(times, name, fn, *args):
  t0 = time.monotonic()
  try:
    return fn(*args)
  finally:
    times[name] = round(time.monotonic() - t0, 3)


class DPThermalCache:
  """DogPilot: read the thermal zones on their own thread and let deviceState use the latest values.

  A sysfs thermal read occasionally blocks for 6-8 s on the road. When that happened inside hardware_thread,
  deviceState stopped and selfdrived raised commIssue ("TAKE CONTROL IMMEDIATELY"). Now a stuck read only
  delays the temperatures; it is logged with the zone name once it returns. age() says how old the values are, so
  hardware_thread can treat temperatures that stop updating as unknown (DP_THERMAL_STALE_S)."""

  def __init__(self, thermal_config):
    self.cfg = thermal_config
    self.lock = threading.Lock()
    self.values = self._read_all()
    self.updated_at = time.monotonic()

  def _read_all(self):
    ret, slow = {}, {}
    for f in fields(self.cfg):
      v = getattr(self.cfg, f.name)
      if v is None:
        continue
      vals = []
      for zone in (v if isinstance(v, list) else [v]):
        t0 = time.monotonic()
        vals.append(zone.read())
        dt = time.monotonic() - t0
        if dt > DP_SLOW_CALL_S:
          slow[zone.name] = round(dt, 2)
      ret[f.name + "TempC"] = vals if isinstance(v, list) else vals[0]
    if slow:
      cloudlog.warning(f"dogpilot: slow thermal read {slow}")
    return ret

  def run(self, end_event):
    while not end_event.is_set():
      try:
        vals = self._read_all()
        with self.lock:
          self.values = vals
          self.updated_at = time.monotonic()
      except Exception:
        cloudlog.exception("dogpilot: thermal read failed")
      end_event.wait(DT_HW)

  def get(self):
    with self.lock:
      return dict(self.values)

  def snapshot(self):
    """(values, read_at): the latest values and the time of the read that produced them, taken together, so the age
    hardware_thread checks belongs to the temperatures it publishes even if a read finishes in between."""
    with self.lock:
      return dict(self.values), self.updated_at

  def age(self):
    """Seconds since the last full read of every zone."""
    with self.lock:
      return time.monotonic() - self.updated_at


def dp_thermal_failsafe(thermal_status, thermal_age_s):
  """DogPilot: the thermal status to publish when the temperatures may have stopped updating (see DP_THERMAL_STALE_S)."""
  if thermal_age_s > DP_THERMAL_STALE_S and thermal_status < ThermalStatus.overheated:
    return ThermalStatus.overheated
  return thermal_status


class DPDeviceStateKeepAlive:
  """DogPilot: keep deviceState flowing while hardware_thread is stuck in a slow sysfs read.

  On the road every sysfs hardware read (thermal zones, power draw, ...) occasionally blocks for 5-20 s
  at once. hardware_thread does several per loop, so deviceState stopped and selfdrived raised commIssue
  ("TAKE CONTROL IMMEDIATELY"). If no real deviceState has gone out for KEEPALIVE_AFTER_S, this republishes
  the last one at the normal 2 Hz, for at most KEEPALIVE_MAX_S per stall, so a hardwared that is really
  dead still triggers the usual alert. Each stall is logged with its length."""
  KEEPALIVE_AFTER_S = 0.75
  KEEPALIVE_MAX_S = 30.0

  def __init__(self, pm):
    self.pm = pm
    self.lock = threading.Lock()
    self.last_bytes = None
    self.last_real = time.monotonic()
    self.last_sent = self.last_real
    self.repeats = 0

  def send(self, msg):
    dat = msg.to_bytes()
    with self.lock:
      self.pm.send("deviceState", dat)
      now = time.monotonic()
      if self.repeats:
        cloudlog.warning(f"dogpilot: deviceState kept alive {self.repeats}x over a {now - self.last_real:.1f} s hardwared stall")
        self.repeats = 0
      self.last_bytes = dat
      self.last_real = self.last_sent = now

  def tick(self):
    with self.lock:
      now = time.monotonic()
      stalled = now - self.last_real
      if self.last_bytes is None or stalled < self.KEEPALIVE_AFTER_S or stalled > self.KEEPALIVE_MAX_S:
        return False
      if now - self.last_sent < DT_HW:
        return False
      msg = messaging.new_message('deviceState', valid=True)
      msg.deviceState = messaging.log_from_bytes(self.last_bytes).deviceState
      self.pm.send("deviceState", msg)
      self.last_sent = now
      self.repeats += 1
      return True

  def run(self, end_event):
    while not end_event.is_set():
      try:
        self.tick()
      except Exception:
        cloudlog.exception("dogpilot: deviceState keep-alive failed")
      end_event.wait(0.1)


def hw_state_thread(end_event, hw_queue):
  """Handles non critical hardware state, and sends over queue"""
  count = 0
  prev_hw_state = None
  prev_usb_topology = set()
  # BluePilot: keep Wi-Fi awake onroad with a Companion phone paired, and for parked camera grants, outside the thermal
  # control loop
  from openpilot.common.bluepilot import is_bluepilot
  if COMMA_HARDWARE and is_bluepilot():
    from openpilot.bluepilot.system.bluetooth.wifi_awake import WifiPower, poll_wifi_power
    wifi_power = WifiPower(note=cloudlog.info)
  else:
    wifi_power = None
  # End BluePilot

  while not end_event.is_set():
    # BluePilot: the network may change between the more expensive modem polls
    if wifi_power is not None:
      poll_wifi_power(wifi_power)
    # End BluePilot
    usb_topology = get_usb_topology()
    usb_changed = usb_topology != prev_usb_topology

    # these are expensive calls. update every 10s or when USB devices change
    if (count % int(10. / DT_HW)) == 0 or usb_changed:
      prev_usb_topology = usb_topology
      times = {}
      try:
        network_type = _dp_timed(times, "get_network_type", HARDWARE.get_network_type)
        modem_temps = _dp_timed(times, "get_modem_temperatures", HARDWARE.get_modem_temperatures)
        if len(modem_temps) == 0 and prev_hw_state is not None:
          modem_temps = prev_hw_state.modem_temps

        tx, rx = _dp_timed(times, "get_modem_data_usage", HARDWARE.get_modem_data_usage)

        hw_state = HardwareState(
          network_type=network_type,
          network_info=_dp_timed(times, "get_network_info", HARDWARE.get_network_info),
          network_strength=_dp_timed(times, "get_network_strength", HARDWARE.get_network_strength, network_type),
          network_stats={'wwanTx': tx, 'wwanRx': rx},
          network_metered=_dp_timed(times, "get_network_metered", HARDWARE.get_network_metered, network_type),
          modem_temps=modem_temps,
          usb_state=get_usb_state(),
        )

        try:
          hw_queue.put_nowait(hw_state)
        except queue.Full:
          pass

        prev_hw_state = hw_state
      except Exception:
        cloudlog.exception("Error getting hardware state")
      if times and max(times.values()) > DP_SLOW_CALL_S:
        cloudlog.warning(f"dogpilot: slow hardware query {times}")

    count += 1
    time.sleep(DT_HW)


def hardware_thread(end_event, hw_queue) -> None:
  system_stats = LinuxSystemStats() if sys.platform == "linux" else None
  pm = messaging.PubMaster(['deviceState'])
  dp_keepalive = DPDeviceStateKeepAlive(pm)
  threading.Thread(target=dp_keepalive.run, args=(end_event,), daemon=True).start()
  sm = messaging.SubMaster(["peripheralState", "gpsLocationExternal", "selfdriveState", "pandaStates", "chestnutState"], poll="pandaStates")
  # BluePilot: a DC charge OBD session (bluepilot/selfdrive/dc_charge) holds the device offroad
  sm_bp = messaging.SubMaster(["dcChargeBP"]) if is_bluepilot() else None
  # End BluePilot

  count = 0

  onroad_conditions: dict[str, bool] = {
    "ignition": False,
    "not_onroad_cycle": True,
    "device_temp_good": True,
  }
  startup_conditions: dict[str, bool] = {}
  startup_conditions_prev: dict[str, bool] = {}

  off_ts: float | None = None
  started_ts: float | None = None
  jetlink_shutdown = JetlinkShutdown()  # BluePilot
  started_seen = False
  startup_blocked_ts: float | None = None
  thermal_status = ThermalStatus.ok

  last_hw_state = HardwareState(
    network_type=NetworkType.none,
    network_info=None,
    network_metered=False,
    network_strength=NetworkStrength.unknown,
    network_stats={'wwanTx': -1, 'wwanRx': -1},
    modem_temps=[],
    usb_state=get_usb_state(),
  )

  all_temp_filter = FirstOrderFilter(0., TEMP_TAU, DT_HW, initialized=False)
  offroad_temp_filter = FirstOrderFilter(0., TEMP_TAU, DT_HW, initialized=False)
  should_start_prev = False
  in_car = False
  engaged_prev = False
  pwrsave = False
  network_metered_prev: bool | None = None
  offroad_cycle_count = 0

  params = Params()
  power_monitor = PowerMonitoring()

  uptime_offroad: float = params.get("UptimeOffroad", return_default=True)
  uptime_onroad: float = params.get("UptimeOnroad", return_default=True)
  last_uptime_ts: float = time.monotonic()

  HARDWARE.initialize_hardware()
  thermal_config = HARDWARE.get_thermal_config()
  dp_thermal = DPThermalCache(thermal_config)
  threading.Thread(target=dp_thermal.run, args=(end_event,), daemon=True).start()
  dp_thermal_stale = False

  fan_controller = FanController(int(1./DT_HW))
  chestnut = Chestnut()
  chestnut_status = ChestnutStatus()
  branch = get_short_branch()

  build_metadata = get_build_metadata()
  is_unsupported_combo = COMMA_HARDWARE and HARDWARE.get_device_type() == "tici" and build_metadata.channel_type != "tici"
  startup_conditions["not_tici"] = not is_unsupported_combo
  onroad_conditions["not_tici"] = not is_unsupported_combo
  set_offroad_alert_if_changed("Offroad_TiciSupport", is_unsupported_combo, extra_text=build_metadata.channel)

  dp_stall_file = _dp_open_stall_file()
  dp_last_iter = time.monotonic()

  while not end_event.is_set():
    if dp_stall_file is not None:
      faulthandler.dump_traceback_later(DP_STALL_DUMP_S, repeat=False, file=dp_stall_file)
    dp_now = time.monotonic()
    if dp_now - dp_last_iter > 2.0:
      cloudlog.warning(f"dogpilot: hardwared main loop stalled {dp_now - dp_last_iter:.1f} s (stacks in {DP_STALL_FILE} if > {DP_STALL_DUMP_S} s)")
    dp_last_iter = dp_now
    sm.update(PANDA_STATES_TIMEOUT)

    pandaStates = sm['pandaStates']
    peripheralState = sm['peripheralState']

    # handle requests to cycle system started state
    if params.get_bool("OnroadCycleRequested"):
      params.put_bool("OnroadCycleRequested", False, block=True)
      offroad_cycle_count = sm.frame
    onroad_conditions["not_onroad_cycle"] = (sm.frame - offroad_cycle_count) >= ONROAD_CYCLE_TIME * SERVICE_LIST['pandaStates'].frequency

    if sm.updated['pandaStates'] and len(pandaStates) > 0:

      # Set ignition based on any panda connected
      onroad_conditions["ignition"] = any(ps.ignitionLine or ps.ignitionCan for ps in pandaStates if ps.pandaType != log.PandaState.PandaType.unknown)

      pandaState = pandaStates[0]

      in_car = pandaState.harnessStatus != log.PandaState.HarnessStatus.notConnected

    elif (time.monotonic() - sm.recv_time['pandaStates']) > DISCONNECT_TIMEOUT:
      if onroad_conditions["ignition"]:
        onroad_conditions["ignition"] = False
        cloudlog.error("panda timed out onroad")

    # Run at 2Hz, plus either edge of ignition
    ign_edge = (started_ts is not None) != all(onroad_conditions.values())
    if (sm.frame % round(SERVICE_LIST['pandaStates'].frequency * DT_HW) != 0) and not ign_edge:
      continue

    msg = messaging.new_message('deviceState', valid=True)
    dp_thermal_values, dp_thermal_read_at = dp_thermal.snapshot()
    msg.deviceState = dp_thermal_values  # DogPilot: was thermal_config.get_msg(), which could block 6-8 s
    msg.deviceState.deviceType = HARDWARE.get_device_type()

    try:
      last_hw_state = hw_queue.get_nowait()
    except queue.Empty:
      pass

    memory_usage = system_stats.memory_usage_percent() if system_stats is not None else 0.
    cpu_usage = system_stats.cpu_usage_percent() if system_stats is not None else []

    msg.deviceState.freeSpacePercent = get_available_percent(default=100.0)
    msg.deviceState.memoryUsagePercent = int(round(memory_usage))
    msg.deviceState.gpuUsagePercent = int(round(HARDWARE.get_gpu_usage_percent()))
    online_cpu_usage = [int(round(n)) for n in cpu_usage]
    offline_cpu_usage = [0., ] * (len(msg.deviceState.cpuTempC) - len(online_cpu_usage))
    msg.deviceState.cpuUsagePercent = online_cpu_usage + offline_cpu_usage

    msg.deviceState.networkType = last_hw_state.network_type
    msg.deviceState.networkMetered = last_hw_state.network_metered
    msg.deviceState.networkStrength = last_hw_state.network_strength
    msg.deviceState.networkStats = last_hw_state.network_stats
    if last_hw_state.network_info is not None:
      msg.deviceState.networkInfo = last_hw_state.network_info

    msg.deviceState.modemTempC = last_hw_state.modem_temps

    msg.deviceState.screenBrightnessPercent = HARDWARE.get_screen_brightness()

    set_usb_state(msg.deviceState, last_hw_state.usb_state)
    chestnut.update(started_ts is None, last_hw_state.usb_state)
    chestnut_state = sm["chestnutState"]
    chestnut_valid = sm.alive["chestnutState"] and sm.valid["chestnutState"]
    chestnut_status.update(started_ts is None or not onroad_conditions["ignition"], branch, last_hw_state.usb_state, chestnut.failed,
                           params.get_bool("ChestnutLoading"), params.get("ChestnutActive"),
                           chestnut_state if chestnut_valid else None, set_offroad_alert_if_changed)
    # this subset is only used for offroad
    temp_sources = [
      msg.deviceState.memoryTempC,
      max(msg.deviceState.cpuTempC, default=0.),
      max(msg.deviceState.gpuTempC, default=0.),
    ]
    offroad_comp_temp = offroad_temp_filter.update(max(temp_sources))

    # this drives the thermal status while onroad
    temp_sources.append(max(msg.deviceState.pmicTempC, default=0.))
    all_comp_temp = all_temp_filter.update(max(temp_sources))
    msg.deviceState.maxTempC = all_comp_temp

    msg.deviceState.fanSpeedPercentDesired = fan_controller.update(all_comp_temp, onroad_conditions["ignition"])
    # BluePilot: never slower than the least speed set under the fan icon (fan_speed.py); the controller can still go faster
    if is_bluepilot():
      msg.deviceState.fanSpeedPercentDesired = fan_speed.at_least(params, msg.deviceState.fanSpeedPercentDesired)
    # End BluePilot

    is_offroad_for_5_min = (started_ts is None) and ((not started_seen) or (off_ts is None) or (time.monotonic() - off_ts > 60 * 5))
    if is_offroad_for_5_min and offroad_comp_temp > OFFROAD_DANGER_TEMP:
      # if device is offroad and already hot without the extra onroad load,
      # we want to cool down first before increasing load
      thermal_status = ThermalStatus.critical
    else:
      current_band = THERMAL_BANDS[thermal_status]
      band_idx = list(THERMAL_BANDS.keys()).index(thermal_status)
      if current_band.min_temp is not None and all_comp_temp < current_band.min_temp:
        thermal_status = list(THERMAL_BANDS.keys())[band_idx - 1]
      elif current_band.max_temp is not None and all_comp_temp > current_band.max_temp:
        thermal_status = list(THERMAL_BANDS.keys())[band_idx + 1]

    # DogPilot: temperatures that stopped updating are unknown: fail safe as overheated (no engaging, soft disable,
    # fan at 100%) until a full read comes back; the bands above then step back down on the real values.
    dp_thermal_age = time.monotonic() - dp_thermal_read_at  # the age of the values published above
    thermal_status = dp_thermal_failsafe(thermal_status, dp_thermal_age)
    if dp_thermal_age > DP_THERMAL_STALE_S:
      if not dp_thermal_stale:
        cloudlog.error(f"dogpilot: no thermal read for {dp_thermal_age:.0f} s, treating the device as overheated")
      dp_thermal_stale = True
    elif dp_thermal_stale:
      cloudlog.warning("dogpilot: thermal reads are back")
      dp_thermal_stale = False

    # **** starting logic ****

    startup_conditions["up_to_date"] = params.get("Offroad_ConnectivityNeeded") is None or params.get_bool("DisableUpdates") or params.get_bool("SnoozeUpdate")
    startup_conditions["no_excessive_actuation"] = params.get("Offroad_ExcessiveActuation") is None
    startup_conditions["not_uninstalling"] = not params.get_bool("DoUninstall")
    startup_conditions["accepted_terms"] = params.get("HasAcceptedTerms") == terms_version
    startup_conditions["accepted_terms_sp"] = params.get("HasAcceptedTermsSP") == terms_version_sp

    # with 2% left, we killall, otherwise the phone will take a long time to boot
    startup_conditions["free_space"] = msg.deviceState.freeSpacePercent > 2
    startup_conditions["completed_training"] = params.get("CompletedTrainingVersion") == training_version
    startup_conditions["not_driver_view"] = not params.get_bool("IsDriverViewEnabled")

    # must be at an engageable thermal band to go onroad
    startup_conditions["device_temp_engageable"] = thermal_status < ThermalStatus.overheated

    startup_conditions["not_flashing_chestnut"] = not chestnut.flashing

    # BluePilot: no drive starts while a power-off waits for JetLink's host to go down
    startup_conditions["not_powering_off"] = not jetlink_shutdown.waiting
    jetlink_shutdown.update_alert(set_offroad_alert_if_changed)
    # End BluePilot

    # BluePilot: offroad while a DC charge OBD session reads the charge module over the OBD-II port. dcChargeBP is sent
    # once a second with holdOffroad set; when the session ends, or its process dies (10 s), the device goes onroad again
    if sm_bp is not None:
      sm_bp.update(0)
      onroad_conditions["not_dc_charge_session"] = not (sm_bp.alive["dcChargeBP"] and sm_bp["dcChargeBP"].holdOffroad)
    # End BluePilot

    # user-forced status
    offroad_mode = params.get_bool("OffroadMode")
    startup_conditions["not_always_offroad"] = not offroad_mode
    onroad_conditions["not_always_offroad"] = not offroad_mode

    # if the temperature enters the danger zone, go offroad to cool down
    onroad_conditions["device_temp_good"] = thermal_status < ThermalStatus.critical
    extra_text = f"{offroad_comp_temp:.1f}C"
    show_alert = (not onroad_conditions["device_temp_good"] or not startup_conditions["device_temp_engageable"]) and onroad_conditions["ignition"]
    set_offroad_alert_if_changed("Offroad_TemperatureTooHigh", show_alert, extra_text=extra_text)

    if show_alert or dp_thermal_stale:  # DogPilot: full fan while the temperatures are unknown too
      msg.deviceState.fanSpeedPercentDesired = 100

    # Handle offroad/onroad transition
    should_start = all(onroad_conditions.values())
    if started_ts is None:
      should_start = should_start and all(startup_conditions.values())

    if should_start != should_start_prev or (count == 0):
      params.put_bool("IsEngaged", False, block=True)
      engaged_prev = False

    if sm.updated['selfdriveState']:
      engaged = sm['selfdriveState'].enabled
      if engaged != engaged_prev:
        params.put_bool("IsEngaged", engaged, block=True)
        engaged_prev = engaged

      try:
        with open('/dev/kmsg', 'w') as kmsg:
          kmsg.write(f"<3>[hardware] engaged: {engaged}\n")
      except Exception:
        pass

    should_pwrsave = not onroad_conditions["ignition"] and msg.deviceState.screenBrightnessPercent < 1e-3
    # BluePilot: the paired Companion can hold the parked comma at full power until the next drive (companion_power.py)
    should_pwrsave = should_pwrsave and not companion_power.held(params)
    # End BluePilot
    if should_pwrsave != pwrsave or (count == 0):
      HARDWARE.set_power_save(should_pwrsave)
    pwrsave = should_pwrsave

    if should_start:
      off_ts = None
      if started_ts is None:
        started_ts = time.monotonic()
        started_seen = True
        if startup_blocked_ts is not None:
          cloudlog.event("Startup after block", block_duration=(time.monotonic() - startup_blocked_ts),
                         startup_conditions=startup_conditions, onroad_conditions=onroad_conditions,
                         startup_conditions_prev=startup_conditions_prev, error=True)
      startup_blocked_ts = None
    else:
      if onroad_conditions["ignition"] and (startup_conditions != startup_conditions_prev):
        cloudlog.event("Startup blocked", startup_conditions=startup_conditions, onroad_conditions=onroad_conditions, error=True)
        startup_conditions_prev = startup_conditions.copy()
        startup_blocked_ts = time.monotonic()

      started_ts = None
      if off_ts is None:
        off_ts = time.monotonic()

    # Offroad power monitoring
    voltage = None if peripheralState.pandaType == log.PandaState.PandaType.unknown else peripheralState.voltage

    power_monitor.calculate(voltage, onroad_conditions["ignition"])
    msg.deviceState.offroadPowerUsageUwh = power_monitor.get_power_used()
    msg.deviceState.carBatteryCapacityUwh = max(0, power_monitor.get_car_battery_capacity())
    current_power_draw = HARDWARE.get_current_power_draw()
    statlog.sample("power_draw", current_power_draw)
    msg.deviceState.powerDrawW = current_power_draw

    som_power_draw = HARDWARE.get_som_power_draw()
    statlog.sample("som_power_draw", som_power_draw)
    msg.deviceState.somPowerDrawW = som_power_draw

    # Check if we need to shut down
    # BluePilot: JetLink's host is asked to power off first, at most JETLINK_SHUTDOWN_CAP_S (DoShutdown only)
    should_shutdown = power_monitor.should_shutdown(onroad_conditions["ignition"], in_car, off_ts, started_seen)
    may_power_off = jetlink_shutdown.step(should_shutdown, f"offroad since {off_ts}")
    # End BluePilot
    if may_power_off:  # BluePilot: was power_monitor.should_shutdown(...) directly
      cloudlog.warning(f"shutting device down, offroad since {off_ts}")
      params.put_bool("DoShutdown", True, block=True)

    msg.deviceState.started = started_ts is not None and not offroad_mode
    msg.deviceState.startedMonoTime = int(1e9*(started_ts or 0))

    last_ping = params.get("LastAthenaPingTime")
    if last_ping is not None:
      msg.deviceState.lastAthenaPingTime = last_ping

    msg.deviceState.thermalStatus = thermal_status
    dp_keepalive.send(msg)  # DogPilot: was pm.send("deviceState", msg); see DPDeviceStateKeepAlive

    statlog.gauge("free_space_percent", msg.deviceState.freeSpacePercent)
    statlog.gauge("gpu_usage_percent", msg.deviceState.gpuUsagePercent)
    statlog.gauge("memory_usage_percent", msg.deviceState.memoryUsagePercent)
    for i, usage in enumerate(msg.deviceState.cpuUsagePercent):
      statlog.gauge(f"cpu{i}_usage_percent", usage)
    for i, temp in enumerate(msg.deviceState.cpuTempC):
      statlog.gauge(f"cpu{i}_temperature", temp)
    for i, temp in enumerate(msg.deviceState.gpuTempC):
      statlog.gauge(f"gpu{i}_temperature", temp)
    statlog.gauge("memory_temperature", msg.deviceState.memoryTempC)
    for i, temp in enumerate(msg.deviceState.pmicTempC):
      statlog.gauge(f"pmic{i}_temperature", temp)
    for i, temp in enumerate(last_hw_state.modem_temps):
      statlog.gauge(f"modem_temperature{i}", temp)
    statlog.gauge("fan_speed_percent_desired", msg.deviceState.fanSpeedPercentDesired)
    statlog.gauge("screen_brightness_percent", msg.deviceState.screenBrightnessPercent)

    # report to server once every 10 minutes, or every 1s when thermally blocked
    rising_edge_started = should_start and not should_start_prev
    status_packet_interval = 1. if show_alert else 600.
    if rising_edge_started or (count % int(status_packet_interval / DT_HW)) == 0:
      dat = {
        'count': count,
        'pandaStates': [strip_deprecated_keys(p.to_dict()) for p in pandaStates],
        'peripheralState': strip_deprecated_keys(peripheralState.to_dict()),
        'location': (strip_deprecated_keys(sm["gpsLocationExternal"].to_dict()) if sm.alive["gpsLocationExternal"] else None),
        'deviceState': strip_deprecated_keys(msg.to_dict())
      }
      cloudlog.event("STATUS_PACKET", **dat)

      # save last one before going onroad
      if rising_edge_started:
        try:
          params.put("LastOffroadStatusPacket", dat, block=True)
        except Exception:
          cloudlog.exception("failed to save offroad status")

    # a param write is a file write and two fsyncs, which keep the storage from going idle. only write on change
    if msg.deviceState.networkMetered != network_metered_prev:
      params.put_bool("NetworkMetered", msg.deviceState.networkMetered)
      network_metered_prev = msg.deviceState.networkMetered

    now_ts = time.monotonic()
    if off_ts:
      uptime_offroad += now_ts - max(last_uptime_ts, off_ts)
    elif started_ts:
      uptime_onroad += now_ts - max(last_uptime_ts, started_ts)
    last_uptime_ts = now_ts

    if (count % int(60. / DT_HW)) == 0:
      params.put("UptimeOffroad", uptime_offroad, block=True)
      params.put("UptimeOnroad", uptime_onroad, block=True)

    count += 1
    should_start_prev = should_start


def main():
  hw_queue = queue.Queue(maxsize=1)
  end_event = threading.Event()

  threads = [
    threading.Thread(target=hw_state_thread, args=(end_event, hw_queue)),
    threading.Thread(target=hardware_thread, args=(end_event, hw_queue)),
  ]

  if COMMA_HARDWARE:
    threads.append(threading.Thread(target=touch_thread, args=(end_event,)))
    threads.append(threading.Thread(target=chestnut_state_thread, args=(end_event,)))

  for t in threads:
    t.start()

  try:
    while True:
      time.sleep(1)
      if not all(t.is_alive() for t in threads):
        break
  finally:
    end_event.set()
    faulthandler.cancel_dump_traceback_later()

  for t in threads:
    t.join()


if __name__ == "__main__":
  main()
