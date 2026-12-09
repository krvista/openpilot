#!/usr/bin/env python3
import sys
import json
import math
import time
import signal
import struct
import threading
import requests
import urllib.parse
from datetime import datetime, timedelta, UTC

from openpilot.cereal import log, messaging
from openpilot.common.api import Api
from openpilot.common.time_helpers import system_time_valid, MIN_DATE, MAX_DATE
from openpilot.common.params import Params
from openpilot.common.serial import Serial
from openpilot.common.swaglog import cloudlog
from openpilot.common.hardware import COMMA_HARDWARE
from openpilot.common.gpio import gpio_init, gpio_set
from openpilot.common.hardware.comma.pins import GPIO

UBLOX_TTY = "/dev/ttyHS0"

UBLOX_ACK = b"\xb5\x62\x05\x01\x02\x00"
UBLOX_NACK = b"\xb5\x62\x05\x00\x02\x00"
UBLOX_SOS_ACK = b"\xb5\x62\x09\x14\x08\x00\x02\x00\x00\x00\x01\x00\x00\x00"
UBLOX_SOS_NACK = b"\xb5\x62\x09\x14\x08\x00\x02\x00\x00\x00\x00\x00\x00\x00"
UBLOX_BACKUP_RESTORE_MSG = b"\xb5\x62\x09\x14\x08\x00\x03"
UBLOX_ASSIST_ACK = b"\xb5\x62\x13\x60\x08\x00"

def set_power(enabled: bool) -> None:
  gpio_init(GPIO.UBLOX_SAFEBOOT_N, True)
  gpio_init(GPIO.GNSS_PWR_EN, True)
  gpio_init(GPIO.UBLOX_RST_N, True)

  gpio_set(GPIO.UBLOX_SAFEBOOT_N, True)
  gpio_set(GPIO.GNSS_PWR_EN, enabled)
  gpio_set(GPIO.UBLOX_RST_N, enabled)

def add_ubx_checksum(msg: bytes) -> bytes:
  A = B = 0
  for b in msg[2:]:
    A = (A + b) % 256
    B = (B + A) % 256
  return msg + bytes([A, B])

def get_assistnow_messages() -> list[bytes]:
  params = Params()
  if token := params.get('AssistNowToken'):
    cloudlog.warning("Downloading AssistNow data directly from u-blox")
    r = requests.get("https://online-live2.services.u-blox.com/GetOnlineData.ashx", params=urllib.parse.urlencode({
      'token': token,
      'gnss': 'gps,glo',
      'datatype': 'eph,alm,aux',
    }, safe=':,'), timeout=5)
  elif dongle_id := params.get('DongleId'):
    cloudlog.warning("Downloading AssistNow data from comma's AGPS proxy")
    api = Api(dongle_id)
    r = api.get(f"v1/{dongle_id}/assist", access_token=api.get_token(), timeout=5)
  else:
    raise RuntimeError("Neither AssistNowToken nor DongleId is configured")

  r.raise_for_status()
  dat = r.content

  # split up messages
  msgs = []
  while len(dat) > 0:
    assert dat[:2] == b"\xB5\x62"
    msg_len = 6 + (dat[5] << 8 | dat[4]) + 2
    msgs.append(dat[:msg_len])
    dat = dat[msg_len:]
  return msgs


class TTYPigeon:
  def __init__(self):
    self.tty = Serial(UBLOX_TTY, baudrate=9600, timeout=0)

  def send(self, dat: bytes) -> None:
    self.tty.write(dat)

  def receive(self) -> bytes:
    dat = b''
    while len(dat) < 0x1000:
      d = self.tty.read(0x40)
      dat += d
      if len(d) == 0:
        break
    return dat

  def set_baud(self, baud: int) -> None:
    self.tty.baudrate = baud

  def wait_for_ack(self, ack: bytes = UBLOX_ACK, nack: bytes = UBLOX_NACK, timeout: float = 0.5) -> bool:
    dat = b''
    st = time.monotonic()
    while True:
      dat += self.receive()
      if ack in dat:
        cloudlog.debug("Received ACK from ublox")
        return True
      elif nack in dat:
        cloudlog.error("Received NACK from ublox")
        return False
      elif time.monotonic() - st > timeout:
        cloudlog.error("No response from ublox")
        raise TimeoutError('No response from ublox')
      time.sleep(0.001)

  def send_with_ack(self, dat: bytes, ack: bytes = UBLOX_ACK, nack: bytes = UBLOX_NACK) -> None:
    self.send(dat)
    self.wait_for_ack(ack, nack)

  def wait_for_backup_restore_status(self, timeout: float = 1.) -> int:
    dat = b''
    st = time.monotonic()
    while True:
      dat += self.receive()
      position = dat.find(UBLOX_BACKUP_RESTORE_MSG)
      if position >= 0 and len(dat) >= position + 11:
        return dat[position + 10]
      elif time.monotonic() - st > timeout:
        cloudlog.error("No backup restore response from ublox")
        raise TimeoutError('No response from ublox')
      time.sleep(0.001)

  def reset_device(self) -> bool:
    # deleting the backup does not always work on first try (mostly on second try)
    for _ in range(5):
      # device cold start
      self.send(b"\xb5\x62\x06\x04\x04\x00\xff\xff\x00\x00\x0c\x5d")
      time.sleep(1) # wait for cold start
      init_baudrate(self)

      # clear configuration
      self.send_with_ack(b"\xb5\x62\x06\x09\x0d\x00\x1f\x1f\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x17\x71\xd7")

      # clear flash memory (almanac backup)
      self.send_with_ack(b"\xB5\x62\x09\x14\x04\x00\x01\x00\x00\x00\x22\xf0")

      # try restoring backup to verify it got deleted
      self.send(b"\xB5\x62\x09\x14\x00\x00\x1D\x60")
      # 1: failed to restore, 2: could restore, 3: no backup
      status = self.wait_for_backup_restore_status()
      if status == 1 or status == 3:
        return True
    return False

def save_almanac(pigeon: TTYPigeon) -> None:
  # store almanac in flash
  pigeon.send(b"\xB5\x62\x09\x14\x04\x00\x00\x00\x00\x00\x21\xEC")
  try:
    if pigeon.wait_for_ack(ack=UBLOX_SOS_ACK, nack=UBLOX_SOS_NACK):
      cloudlog.info("Done storing almanac")
    else:
      cloudlog.error("Error storing almanac")
  except TimeoutError:
    pass

# i6n Phase 65 (report §78-79): the almanac backup never stored on this device — every 5-min UBX-UPD-SOS save while the
# receiver runs was NACKed (5-9 of 5-9 per drive), so each ignition (a cold boot, no network, clock at the OS build date)
# started the GNSS from nothing: first fix 3-7 min. u-blox expects the receiver stopped for the backup, so the backup is
# made the way the receiver accepts it: controlled GNSS stop (UBX-CFG-RST 0x08), create backup, controlled GNSS start
# (0x09; RAM data kept = hot start, ~1-2 s without GNSS — locationd keeps running on IMU / camera, GNSS is never used for
# steering). Once per boot, after ALMANAC_FIX_MIN_S of fix in total (a full almanac takes 12.5 min of tracking; tunnels
# only pause it), at a standstill — or anywhere once ALMANAC_FIX_ANYWAY_S of fix has passed without one. Retried after
# ALMANAC_RETRY_S, at most ALMANAC_MAX_TRIES per boot. Kill: ALMANAC_SAVE_STOPPED = False (periodic save while running).
ALMANAC_SAVE_STOPPED = True
ALMANAC_FIX_MIN_S = 12.5 * 60.    # total fix time before the almanac is complete enough to keep
ALMANAC_FIX_ANYWAY_S = 25 * 60.   # total fix time after which no standstill is waited for
ALMANAC_FIX_STALE_S = 2.          # fix time only counts while fix messages keep coming
ALMANAC_STANDSTILL_S = 2.         # stopped for this long (a red light) before the receiver is paused
ALMANAC_STANDSTILL_MS = 0.3
ALMANAC_RETRY_S = 5 * 60.
ALMANAC_MAX_TRIES = 3
ALMANAC_SOS_TIMEOUT_S = 2.        # flash write
UBLOX_GNSS_STOP = b"\xB5\x62\x06\x04\x04\x00\x00\x00\x08\x00\x16\x74"
UBLOX_GNSS_START = b"\xB5\x62\x06\x04\x04\x00\x00\x00\x09\x00\x17\x76"
UBLOX_SOS_CREATE = b"\xB5\x62\x09\x14\x04\x00\x00\x00\x00\x00\x21\xEC"


def save_almanac_stopped(pigeon) -> bool:
  """Phase 65: stop the receiver, store the almanac backup in flash, start the receiver again. Returns success."""
  ok = False
  pigeon.send(UBLOX_GNSS_STOP)
  time.sleep(0.1)
  pigeon.receive()   # drop what was in flight
  pigeon.send(UBLOX_SOS_CREATE)
  try:
    ok = pigeon.wait_for_ack(ack=UBLOX_SOS_ACK, nack=UBLOX_SOS_NACK, timeout=ALMANAC_SOS_TIMEOUT_S)
  except TimeoutError:
    ok = False
  finally:
    pigeon.send(UBLOX_GNSS_START)
  if ok:
    cloudlog.warning("Done storing almanac (receiver stopped)")
  else:
    cloudlog.error("Error storing almanac (receiver stopped)")
  return ok


class AlmanacSaver:
  """Phase 65: decides when to make the stopped-receiver backup (pure state machine, fed with monotonic time,
  GNSS fix and vehicle speed)."""
  def __init__(self):
    self.fix_total = 0.0
    self.last_fix_t: float | None = None
    self.has_fix = False
    self.still_since: float | None = None
    self.last_try_t: float | None = None
    self.tries = 0
    self.saved = False

  def update(self, now: float, has_fix: bool | None, v_ego: float | None) -> bool:
    """Feed the latest state (None = no new message); returns True when a backup should be made now."""
    if has_fix is not None:
      if has_fix and self.has_fix and self.last_fix_t is not None and now - self.last_fix_t <= ALMANAC_FIX_STALE_S:
        self.fix_total += now - self.last_fix_t
      self.has_fix = has_fix
      self.last_fix_t = now
    elif self.last_fix_t is not None and now - self.last_fix_t > ALMANAC_FIX_STALE_S:
      self.has_fix = False
    if v_ego is not None:
      if v_ego < ALMANAC_STANDSTILL_MS:
        self.still_since = now if self.still_since is None else self.still_since
      else:
        self.still_since = None
    if self.saved or self.tries >= ALMANAC_MAX_TRIES or not self.has_fix or self.fix_total < ALMANAC_FIX_MIN_S:
      return False
    still = self.still_since is not None and now - self.still_since >= ALMANAC_STANDSTILL_S
    spaced = self.last_try_t is None or now - self.last_try_t >= ALMANAC_RETRY_S
    return spaced and (still or self.fix_total >= ALMANAC_FIX_ANYWAY_S)

  def done(self, now: float, ok: bool) -> None:
    self.tries += 1
    self.last_try_t = now
    self.saved = ok


# i6n Phase 142 (log-8, owner decision): GNSS assist from the last fix. The device has no RTC backup: every ignition starts
# with the clock at the OS build date (system_time_valid() False), so the receiver was never told the time (only the
# Phase 65 almanac was restored) and the first fix took 100-330 s on 25 of 29 routes. Now:
#   save  pigeond keeps the last good fix (gpsLocationExternal: fix flag, finite, horizontal accuracy <= GNSS_ASSIST_MAX_HACC_M,
#         plausible UTC) in the GnssLastFix param - the first good fix of a boot, then at most once per
#         GNSS_ASSIST_SAVE_PERIOD_S (never per frame); Params writes atomically (temp file + rename), asynchronously.
#   boot  only when the system time is invalid: after the almanac restore, UBX-MGA-INI-TIME_UTC and UBX-MGA-INI-POS_LLH
#         from that fix with wide accuracies. The saved time is only a LOWER bound of the true time (the car may have been
#         parked for any length of time since), so the time sent is the saved time + GNSS_ASSIST_TIME_ACC_S with an
#         accuracy of GNSS_ASSIST_TIME_ACC_S (the largest tAccS the message carries, 65535 s = 18.2 h): the declared window
#         [saved, saved + 36.4 h] covers every stop up to a day and a half (errands, overnight, a working day); a longer
#         stop falls outside it and the receiver ends up where it is today (it re-acquires without trusting the hint).
#         The position: the car only moves with the device on, so the last fix is near, but the fix can be lost well
#         before parking (tunnel, car park) or the car carried (ferry, tow): GNSS_ASSIST_POS_ACC_M (100 km) - for the
#         satellite visibility a 100 km error is nothing.
#   Never blocks or fails the boot: a missing / corrupt / implausible param sends nothing; each message is sent on its own
#   and waits for its UBX-MGA-ACK (send_with_ack's timeout); a timeout is logged and ignored and the other message is
#   still sent (it does not re-run the init). The param stays on the device (DONT_LOG: not in any log's initData; not a
#   sunnylink BACKUP key; sunnylinkd getParams refuses it). Kill: GNSS_ASSIST_SAVED = False (nothing saved, nothing
#   sent; HEAD behaviour).
#   Watch: after a stop longer than ~36 h (a weekend) the true time is outside the declared window; compare the first
#   gpsLocationExternal.hasFix time with HEAD's 100-330 s on that drive and use GNSS_ASSIST_SAVED = False if it is worse.
GNSS_ASSIST_SAVED = True
GNSS_ASSIST_PARAM = "GnssLastFix"
GNSS_ASSIST_SAVE_PERIOD_S = 60.
GNSS_ASSIST_MAX_HACC_M = 50.
GNSS_ASSIST_TIME_ACC_S = 65535            # U2 maximum of UBX-MGA-INI-TIME_UTC.tAccS (18.2 h)
GNSS_ASSIST_POS_ACC_M = 100e3             # 100 km
GNSS_ASSIST_ALT_RANGE_M = (-500., 9000.)  # height above the WGS84 ellipsoid


def _fix_plausible(t_ms, lat, lon, alt) -> bool:
  try:
    t_ms, lat, lon, alt = int(t_ms), float(lat), float(lon), float(alt)
  except (TypeError, ValueError, OverflowError):
    return False
  if not all(map(math.isfinite, (lat, lon, alt))):
    return False
  if not (-90. <= lat <= 90. and -180. <= lon <= 180. and GNSS_ASSIST_ALT_RANGE_M[0] <= alt <= GNSS_ASSIST_ALT_RANGE_M[1]):
    return False
  if lat == 0. and lon == 0.:
    return False
  return MIN_DATE.replace(tzinfo=UTC).timestamp() * 1e3 <= t_ms < MAX_DATE.replace(tzinfo=UTC).timestamp() * 1e3


class GnssFixSaver:
  """Phase 142: decides when the last good fix is written (pure; fed with monotonic time and gpsLocationExternal)."""
  def __init__(self):
    self.last_save_t: float | None = None

  @staticmethod
  def good_fix(gps) -> dict | None:
    try:
      if not gps.hasFix:
        return None
      hacc = float(gps.horizontalAccuracy)
      if not (math.isfinite(hacc) and 0. < hacc <= GNSS_ASSIST_MAX_HACC_M):
        return None
      t_ms, lat, lon, alt = int(gps.unixTimestampMillis), float(gps.latitude), float(gps.longitude), float(gps.altitude)
    except (AttributeError, TypeError, ValueError, OverflowError):
      return None
    if not _fix_plausible(t_ms, lat, lon, alt):
      return None
    return {"t_ms": t_ms, "lat": round(lat, 7), "lon": round(lon, 7), "alt": round(alt, 1), "hacc": round(hacc, 1)}

  def update(self, now: float, gps) -> dict | None:
    """the fix to save now, or None (first good fix of the boot, then at most once per GNSS_ASSIST_SAVE_PERIOD_S)"""
    if self.last_save_t is not None and now - self.last_save_t < GNSS_ASSIST_SAVE_PERIOD_S:
      return None
    fix = self.good_fix(gps)
    if fix is not None:
      self.last_save_t = now
    return fix


def load_last_fix(params) -> dict | None:
  """the saved fix, or None when missing / corrupt / implausible (never raises)"""
  try:
    d = params.get(GNSS_ASSIST_PARAM)
    if isinstance(d, (bytes, str)):
      d = json.loads(d)
    if not isinstance(d, dict):
      return None
    fix = {"t_ms": int(d["t_ms"]), "lat": float(d["lat"]), "lon": float(d["lon"]), "alt": float(d["alt"])}
  except Exception:  # a corrupt param must never stop pigeond
    return None
  return fix if _fix_plausible(fix["t_ms"], fix["lat"], fix["lon"], fix["alt"]) else None


def mga_ini_time_utc(t: datetime, acc_s: int) -> bytes:
  """UBX-MGA-INI-TIME_UTC (0x13 0x40, 24 bytes): type 0x10, version 0, ref 0 (none: on receipt), leapSecs -128 (unknown),
  year .. second, ns, tAccS (s), tAccNs (ns) - the same layout as the system-time message below"""
  return add_ubx_checksum(b"\xB5\x62\x13\x40\x18\x00" + struct.pack("<BBBBHBBBBBxIHxxI",
    0x10, 0x00, 0x00, 0x80, t.year, t.month, t.day, t.hour, t.minute, t.second, 0,
    max(0, min(int(acc_s), 0xFFFF)), 0))


def mga_ini_pos_llh(lat: float, lon: float, alt_m: float, acc_m: float) -> bytes:
  """UBX-MGA-INI-POS_LLH (0x13 0x40, 20 bytes): type 0x01, version 0, reserved1[2], lat / lon (I4, 1e-7 deg),
  alt (I4, cm above the WGS84 ellipsoid), posAcc (U4, cm)"""
  return add_ubx_checksum(b"\xB5\x62\x13\x40\x14\x00" + struct.pack("<BBxxiiiI",
    0x01, 0x00, int(round(lat * 1e7)), int(round(lon * 1e7)), int(round(alt_m * 100.)),
    max(0, min(int(round(acc_m * 100.)), 0xFFFFFFFF))))


def gnss_assist_messages(fix: dict) -> list[bytes]:
  """Phase 142: the two assist messages for a saved fix (time first, then position)"""
  t_saved = datetime.fromtimestamp(fix["t_ms"] / 1e3, UTC).replace(tzinfo=None)
  t_sent = t_saved + timedelta(seconds=GNSS_ASSIST_TIME_ACC_S)   # centre of [saved, saved + 2 x acc]
  return [mga_ini_time_utc(t_sent, GNSS_ASSIST_TIME_ACC_S),
          mga_ini_pos_llh(fix["lat"], fix["lon"], fix["alt"], GNSS_ASSIST_POS_ACC_M)]


def send_gnss_assist(pigeon, params=None) -> bool:
  """Phase 142: on a boot with an invalid clock, the saved fix as time + position hints. Never raises."""
  if not GNSS_ASSIST_SAVED:
    return False
  try:
    fix = load_last_fix(params if params is not None else Params())
    if fix is None:
      cloudlog.warning("GNSS assist: no saved fix")
      return False
    msgs = gnss_assist_messages(fix)
  except Exception:
    cloudlog.exception("GNSS assist: could not build the assist messages")
    return False
  acked = 0
  for name, msg in zip(("time", "position"), msgs, strict=True):
    # each message on its own: a missing ACK for the time hint does not drop the position hint
    try:
      pigeon.send_with_ack(msg, ack=UBLOX_ASSIST_ACK)
      acked += 1
    except Exception:  # TimeoutError (no MGA ACK) or anything else: the boot goes on without it
      cloudlog.exception(f"GNSS assist: no answer to the saved {name}")
  if acked:
    cloudlog.warning(f"GNSS assist: sent saved time and position to ublox ({acked}/{len(msgs)} answered)")
  return acked > 0


def init_baudrate(pigeon: TTYPigeon):
  # ublox default setting on startup is 9600 baudrate
  pigeon.set_baud(9600)

  # $PUBX,41,1,0007,0003,460800,0*15\r\n
  pigeon.send(b"\x24\x50\x55\x42\x58\x2C\x34\x31\x2C\x31\x2C\x30\x30\x30\x37\x2C\x30\x30\x30\x33\x2C\x34\x36\x30\x38\x30\x30\x2C\x30\x2A\x31\x35\x0D\x0A")
  time.sleep(0.1)
  pigeon.set_baud(460800)


def init_pigeon(pigeon: TTYPigeon) -> bool:
  # try initializing a few times
  for _ in range(10):
    try:

      # setup port config
      pigeon.send_with_ack(b"\xb5\x62\x06\x00\x14\x00\x03\xFF\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x01\x00\x01\x00\x00\x00\x00\x00\x1E\x7F")
      pigeon.send_with_ack(b"\xb5\x62\x06\x00\x14\x00\x00\xFF\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x19\x35")
      pigeon.send_with_ack(b"\xb5\x62\x06\x00\x14\x00\x01\x00\x00\x00\xC0\x08\x00\x00\x00\x08\x07\x00\x01\x00\x01\x00\x00\x00\x00\x00\xF4\x80")
      pigeon.send_with_ack(b"\xb5\x62\x06\x00\x14\x00\x04\xFF\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x1D\x85")
      pigeon.send_with_ack(b"\xb5\x62\x06\x00\x00\x00\x06\x18")
      pigeon.send_with_ack(b"\xb5\x62\x06\x00\x01\x00\x01\x08\x22")
      pigeon.send_with_ack(b"\xb5\x62\x06\x00\x01\x00\x03\x0A\x24")

      # UBX-CFG-RATE (0x06 0x08)
      pigeon.send_with_ack(b"\xB5\x62\x06\x08\x06\x00\x64\x00\x01\x00\x00\x00\x79\x10")

      # UBX-CFG-NAV5 (0x06 0x24)
      pigeon.send_with_ack(b"\xB5\x62\x06\x24\x24\x00\x05\x00\x04\x03\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x5A\x63")

      # UBX-CFG-ODO (0x06 0x1E)
      pigeon.send_with_ack(b"\xB5\x62\x06\x1E\x14\x00\x00\x00\x00\x00\x01\x03\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x3C\x37")
      pigeon.send_with_ack(b"\xB5\x62\x06\x39\x08\x00\xFF\xAD\x62\xAD\x1E\x63\x00\x00\x83\x0C")
      pigeon.send_with_ack(b"\xB5\x62\x06\x23\x28\x00\x00\x00\x00\x04\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x01\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x56\x24")

      # UBX-CFG-NAV5 (0x06 0x24)
      pigeon.send_with_ack(b"\xB5\x62\x06\x24\x00\x00\x2A\x84")
      pigeon.send_with_ack(b"\xB5\x62\x06\x23\x00\x00\x29\x81")
      pigeon.send_with_ack(b"\xB5\x62\x06\x1E\x00\x00\x24\x72")
      pigeon.send_with_ack(b"\xB5\x62\x06\x39\x00\x00\x3F\xC3")

      # UBX-CFG-MSG (set message rate)
      pigeon.send_with_ack(b"\xB5\x62\x06\x01\x03\x00\x01\x07\x01\x13\x51")
      pigeon.send_with_ack(b"\xB5\x62\x06\x01\x03\x00\x02\x15\x01\x22\x70")
      pigeon.send_with_ack(b"\xB5\x62\x06\x01\x03\x00\x02\x13\x01\x20\x6C")
      pigeon.send_with_ack(b"\xB5\x62\x06\x01\x03\x00\x0A\x09\x01\x1E\x70")
      pigeon.send_with_ack(b"\xB5\x62\x06\x01\x03\x00\x0A\x0B\x01\x20\x74")
      pigeon.send_with_ack(b"\xB5\x62\x06\x01\x03\x00\x01\x35\x01\x41\xAD")
      cloudlog.debug("pigeon configured")

      # try restoring almanac backup
      pigeon.send(b"\xB5\x62\x09\x14\x00\x00\x1D\x60")
      restore_status = pigeon.wait_for_backup_restore_status()
      if restore_status == 2:
        cloudlog.warning("almanac backup restored")
      elif restore_status == 3:
        cloudlog.warning("no almanac backup found")
      else:
        cloudlog.error(f"failed to restore almanac backup, status: {restore_status}")

      # sending time to ublox
      if system_time_valid():
        t_now = datetime.now(UTC).replace(tzinfo=None)
        cloudlog.warning("Sending current time to ublox")

        # UBX-MGA-INI-TIME_UTC
        msg = add_ubx_checksum(b"\xB5\x62\x13\x40\x18\x00" + struct.pack("<BBBBHBBBBBxIHxxI",
          0x10,
          0x00,
          0x00,
          0x80,
          t_now.year,
          t_now.month,
          t_now.day,
          t_now.hour,
          t_now.minute,
          t_now.second,
          0,
          30,
          0
        ))
        pigeon.send_with_ack(msg, ack=UBLOX_ASSIST_ACK)
      else:
        send_gnss_assist(pigeon)   # Phase 142: the last fix's time and position, wide accuracies

      cloudlog.warning("Pigeon GPS on!")
      break
    except TimeoutError:
      cloudlog.warning("Initialization failed, trying again!")
  else:
    cloudlog.warning("Failed to initialize pigeon")
    return False
  return True

def deinitialize_and_exit(pigeon: TTYPigeon | None):
  if pigeon is not None:
    # controlled GNSS stop
    pigeon.send(b"\xB5\x62\x06\x04\x04\x00\x00\x00\x08\x00\x16\x74")

  # turn off power and exit cleanly
  set_power(False)
  sys.exit(0)

def init(pigeon: TTYPigeon) -> None:
  # register exit handler
  signal.signal(signal.SIGINT, lambda sig, frame: deinitialize_and_exit(pigeon))

  # power cycle ublox
  set_power(False)
  time.sleep(0.1)
  set_power(True)
  time.sleep(0.5)

  init_baudrate(pigeon)
  init_pigeon(pigeon)

def run_receiving(duration: int = 0):
  pm = messaging.PubMaster(['ubloxRaw'])

  pigeon = TTYPigeon()
  init(pigeon)

  start_time = time.monotonic()
  last_almanac_save = time.monotonic()
  almanac = AlmanacSaver()                                          # Phase 65
  sm = messaging.SubMaster(['gpsLocationExternal', 'carState']) if (ALMANAC_SAVE_STOPPED or GNSS_ASSIST_SAVED) else None
  last_sm_t = 0.0
  fix_saver = GnssFixSaver()                                        # Phase 142
  params = Params()
  assist_attempted = False
  assist_messages = None

  def download_assistnow() -> None:
    nonlocal assist_messages
    sm = messaging.SubMaster(['deviceState'])
    while assist_messages is None:
      sm.update(1000)
      if system_time_valid() and sm['deviceState'].networkType != log.DeviceState.NetworkType.none:
        try:
          assist_messages = get_assistnow_messages()
        except Exception:
          cloudlog.warning("failed to get AssistNow messages")
      time.sleep(10.)
  threading.Thread(target=download_assistnow, daemon=True).start()

  while (duration == 0) or (time.monotonic() - start_time < duration):
    if assist_messages is not None and not assist_attempted:
      assist_attempted = True
      try:
        for msg in assist_messages:
          pigeon.send_with_ack(msg, ack=UBLOX_ASSIST_ACK)
        cloudlog.warning("AssistNow messages sent")
      except Exception:
        cloudlog.warning("failed to send AssistNow messages")

    dat = pigeon.receive()
    if len(dat) > 0:
      if dat[0] == 0x00:
        cloudlog.warning("received invalid data from ublox, re-initing!")
        init(pigeon)
        assist_attempted = False
        continue

      # send out to socket
      msg = messaging.new_message('ubloxRaw', len(dat), valid=True)
      msg.ubloxRaw = dat[:]
      pm.send('ubloxRaw', msg)

      polled = gps_updated = False
      now = time.monotonic()
      if sm is not None and now - last_sm_t >= 0.25:
        last_sm_t = now
        sm.update(0)
        polled = True
        gps_updated = sm.updated['gpsLocationExternal']
      if ALMANAC_SAVE_STOPPED:
        # Phase 65: one stopped-receiver backup per boot, at a standstill after a long continuous fix
        if polled:
          has_fix = sm['gpsLocationExternal'].hasFix if gps_updated else None
          v_ego = sm['carState'].vEgo if sm.updated['carState'] else None
          if almanac.update(now, has_fix, v_ego):
            almanac.done(now, save_almanac_stopped(pigeon))
      # save almanac every 5 minutes (pre-Phase-65 path)
      elif (time.monotonic() - last_almanac_save) > 60*5:
        save_almanac(pigeon)
        last_almanac_save = time.monotonic()
      if GNSS_ASSIST_SAVED and gps_updated:
        # Phase 142: the last good fix for the next boot's assist (first good fix, then once a minute at most)
        if (fix := fix_saver.update(now, sm['gpsLocationExternal'])) is not None:
          try:
            params.put(GNSS_ASSIST_PARAM, fix)   # non-blocking; written atomically by Params
          except Exception:  # e.g. an old params build without the key: never stop pigeond
            cloudlog.exception("GNSS assist: could not save the fix")
    else:
      # prevent locking up a CPU core if ublox disconnects
      time.sleep(0.001)


def main():
  assert COMMA_HARDWARE, "unsupported hardware for pigeond"
  run_receiving()

if __name__ == "__main__":
  main()
