"""Phase 96 (report §135): low-speed handoff to the factory LFA (values.py LFA_HANDOFF*, off).
Below LFA_HANDOFF_ON_KPH with MADS on the 72a loop switches the factory LFA on (icon 0 without a press for the confirm
time -> one pulse, same waits / rate window / give-up), above LFA_HANDOFF_OFF_KPH or with MADS off the hold-off switches
it off again; no pulse at standstill, and a switch-on leaves the last pulses of the rate window to the switch-off. One attempt per
visit: if it switches itself off or never comes on, we steer until the next visit.
The car side is the FactoryLfa model of test_phase72."""
import numpy as np
import pytest

from phase_tests.harness import Sim
from phase_tests.test_phase72 import FactoryLfa
from opendbc.car.hyundai.values import CarControllerParams as P
import opendbc.car.hyundai.carcontroller as ccmod

KPH = 1 / 3.6
NAMES = ("LFA_HANDOFF", "LFA_HANDOFF_ON_KPH", "LFA_HANDOFF_OFF_KPH", "LFA_HANDOFF_MAX_TRIES", "LFA_HANDOFF_RESERVE",
         "LFA_HOLD_OFF_MAX_PULSES")


@pytest.fixture
def on():
  saved = {k: getattr(P, k) for k in NAMES}
  P.LFA_HANDOFF = True
  yield P
  for k, v in saved.items():
    setattr(P, k, v)


def drive(sim, car, kph, mads=True, pressed=None, **kw):
  """kph: a sequence of speeds, one per frame; returns the per-frame button bit and car state"""
  sim.cc._cc_sp.mads.enabled = bool(mads)
  bits, st = [], []
  for i, k in enumerate(kph):
    p = pressed(i) if callable(pressed) else pressed
    sim.step(v=k * KPH, lfa_state=car.state, pressed=p, **kw)
    b = int(sim.lkas_alt()["LFA_BUTTON"]); bits.append(b); st.append(car.state)
    car.step(b)
  return np.array(bits), np.array(st)


@pytest.fixture
def off():
  saved = P.LFA_HANDOFF
  P.LFA_HANDOFF = False
  yield P
  P.LFA_HANDOFF = saved


def test_shipped_values():
  assert P.LFA_HANDOFF is False
  assert P.LFA_HANDOFF_ON_KPH == 20.0 and P.LFA_HANDOFF_OFF_KPH == 30.0


def test_switch_off_is_the_hold_off(off):
  # off (default): at 10 km/h the factory LFA is never switched on, and one that is on is switched off
  sim, car = Sim(), FactoryLfa(state=0)
  bits, _ = drive(sim, car, [10.0] * 3000)
  assert bits.sum() == 0 and car.state == 0 and not sim.cc.lfa_handoff
  sim, car = Sim(), FactoryLfa(state=2)
  drive(sim, car, [10.0] * 600)
  assert len(car.pulses) == 1 and car.state == 0


def test_below_the_handoff_speed_it_is_switched_on_once(on):
  sim, car = Sim(), FactoryLfa(state=0)
  bits, st = drive(sim, car, [10.0] * 3000)
  assert len(car.pulses) == 1 and 30 <= car.pulses[0] <= 33          # 0.3 s of 'off', then one pulse
  assert car.state == 2 and sim.cc.lfa_handoff
  assert bits[100:].sum() == 0                                      # on stays on: nothing more is sent


def test_hysteresis_and_take_back(on):
  sim, car = Sim(), FactoryLfa(state=0)
  drive(sim, car, [15.0] * 300)
  assert car.state == 2
  drive(sim, car, [25.0] * 3000 + [29.9] * 500)                     # up to the take-back speed: stays with the factory LFA
  assert car.state == 2 and len(car.pulses) == 1
  bits, st = drive(sim, car, [30.5] * 400)                          # above it: the hold-off switches it off
  assert len(car.pulses) == 2 and car.state == 0 and not sim.cc.lfa_handoff
  k = car.pulses[1] - (300 + 3500)                                  # frame of the take-back pulse in the last block
  assert 30 <= k <= 33                                              # the 0.3 s confirm
  assert bits[k + 2:].sum() == 0
  drive(sim, car, [25.0] * 2000)                                    # back below 30 but not below 20: stays off
  assert car.state == 0 and len(car.pulses) == 2
  drive(sim, car, [19.0] * 100)
  assert len(car.pulses) == 3


def test_no_pulse_at_standstill(on):
  sim, car = Sim(), FactoryLfa(state=0)
  bits, _ = drive(sim, car, [0.0] * 3000)                           # zone from the start, stopped: nothing sent
  assert bits.sum() == 0 and sim.cc.lfa_handoff and car.state == 0
  drive(sim, car, [3.0] * 50)                                       # moving: at once (the confirm time has run)
  assert len(car.pulses) == 1 and car.pulses[0] == 3001 and car.state == 2
  # MADS switched off at a stop: the factory LFA is left on while stopped and switched off as the car moves
  bits, _ = drive(sim, car, [0.0] * 6000, mads=False)
  assert bits.sum() == 0 and car.state == 2 and sim.cc.lfa_hold_give_up == 0
  drive(sim, car, [3.0] * 200, mads=False)
  assert len(car.pulses) == 2 and car.pulses[1] == 3050 + 6000 + 1 and car.state in (3, 0)


def test_switch_off_keeps_standstill_pulses(off):
  # without the switch the hold-off pulses at standstill as before
  sim, car = Sim(), FactoryLfa(state=2)
  drive(sim, car, [0.0] * 600)
  assert len(car.pulses) == 1


def test_mads_off_means_hold_off(on):
  sim, car = Sim(), FactoryLfa(state=0)
  drive(sim, car, [10.0] * 2000, mads=False)
  assert car.state == 0 and not car.pulses
  drive(sim, car, [10.0] * 300)
  assert car.state == 2
  drive(sim, car, [10.0] * 400, mads=False)                         # MADS switched off: switched off at once
  assert car.state == 0 and len(car.pulses) == 2


def test_no_switch_on_pulse_while_the_driver_presses(on):
  sim, car = Sim(), FactoryLfa(state=0)
  bits, _ = drive(sim, car, [10.0] * 500, pressed=True)
  assert bits.sum() == 0 and car.state == 0
  drive(sim, car, [10.0] * 300, pressed=lambda i: i < 100)          # released: 0.3 s later
  assert len(car.pulses) == 1 and 500 + 100 + 30 <= car.pulses[0] <= 500 + 100 + 33 and car.state == 2


def test_releasing_and_unknown_never_pulse(on):
  for st in (3, -1):
    sim = Sim(); sim.cc._cc_sp.mads.enabled = True; bits = []
    for _ in range(1500):
      sim.step(v=10.0 * KPH, lfa_state=st); bits.append(int(sim.lkas_alt()["LFA_BUTTON"]))
    assert sum(bits) == 0, st


def test_it_never_comes_on_then_we_steer(on):
  # the car ignores the switch-on: LFA_HANDOFF_MAX_TRIES pulses (with the hold-off's wait between), then none for the
  # rest of the visit - no endless button pulses; the next visit below the handoff speed tries again
  sim, car = Sim(), FactoryLfa(state=0, ignore=True)
  drive(sim, car, [5.0] * 6000)
  assert len(car.pulses) == P.LFA_HANDOFF_MAX_TRIES and np.diff(car.pulses).tolist() == [151]
  assert sim.cc.lfa_handoff_done and sim.cc.lfa_hold_give_up == 0
  car.ignore = False
  drive(sim, car, [5.0] * 1000)
  assert car.state == 0                                            # still the same visit: no new attempt
  drive(sim, car, [40.0] * 100 + [10.0] * 200)
  assert car.state == 2                                            # a new visit: switched on again


def test_it_switches_itself_off_then_we_steer(on):
  # the factory LFA comes on, later switches itself off (its own hands-off escalation, a fault, the driver's button):
  # it is not switched on again in that visit, whatever its icon does - its own warnings and lockouts stay as they are
  sim, car = Sim(), FactoryLfa(state=0)
  drive(sim, car, [10.0] * 300)
  assert car.state == 2 and len(car.pulses) == 1
  for off in (0, 3):
    car.state = off
    bits, st = drive(sim, car, [10.0] * 3000)
    assert bits.sum() == 0 and set(st.tolist()) <= {0, 3}
  car.state = 1                                                    # the driver switches it on: left alone
  bits, _ = drive(sim, car, [10.0] * 300)
  assert bits.sum() == 0


def test_mads_paused(on):
  # no switch-on while MADS is paused; a pause while it is on takes it back for the rest of the visit
  sim, car = Sim(), FactoryLfa(state=0)
  mads = sim.cc._cc_sp.mads
  mads.active = False
  bits, _ = drive(sim, car, [10.0] * 600)
  assert bits.sum() == 0
  mads.active = True
  drive(sim, car, [10.0] * 300)
  assert car.state == 2
  mads.active = False
  drive(sim, car, [10.0] * 300)
  assert car.state == 0
  mads.active = True
  bits, _ = drive(sim, car, [10.0] * 1000)
  assert bits.sum() == 0 and car.state == 0


def test_braking_to_a_stop_keeps_it_on(on):
  # route ba: op lateral drops (CC.latActive False) while braking below ~4 km/h; the factory LFA stays on through the
  # stop and the restart, no pulse
  sim, car = Sim(), FactoryLfa(state=0)
  drive(sim, car, [15.0] * 300)
  assert car.state == 2
  n = len(car.pulses)
  kph = list(np.linspace(15.0, 0.0, 300)) + [0.0] * 500 + list(np.linspace(0.0, 15.0, 300))
  st = []
  for k in kph:
    sim.step(v=k * KPH, lfa_state=car.state, lat_active=k > 4.0)
    st.append(car.state); car.step(int(sim.lkas_alt()["LFA_BUTTON"]))
  assert len(car.pulses) == n and set(st) == {2}


def test_no_switch_on_with_an_lfa_fault(on):
  sim, car = Sim(), FactoryLfa(state=0)
  bits, _ = drive(sim, car, [10.0] * 1500, fault_lfa=1)
  assert bits.sum() == 0
  bits, _ = drive(sim, car, [10.0] * 300)
  assert car.state == 2


def test_ignored_pulses_low_then_ignored_off_pulses_high(on):
  # switch-ons ignored at 10 km/h, the last accepted, then 100 km/h with two switch-off pulses ignored: the hold-off
  # still has pulses left, never pauses, and the factory LFA is off within the 72a waits
  sim, car = Sim(), FactoryLfa(state=0, ignore=True)
  drive(sim, car, [10.0] * 160)
  car.ignore = False
  drive(sim, car, [10.0] * 400)
  assert car.state == 2
  n0 = len(car.pulses); car.ignore = True
  paused, st = 0, []
  for k in range(3000):
    if len(car.pulses) >= n0 + 2:
      car.ignore = False
    sim.step(v=100.0 * KPH, lfa_state=car.state); car.step(int(sim.lkas_alt()["LFA_BUTTON"]))
    paused += sim.cc.lfa_hold_give_up > 0; st.append(car.state)
  assert paused == 0 and st[-1] == 0 and st.count(2) < 700


def test_stop_and_go_pulses_stay_under_the_rate_limit(on):
  # 10 s cycles 0 -> 40 -> 0 km/h would be 12 pulses a minute, then 50 km/h: the switch-ons leave the last two pulses of
  # the rate window to the switch-offs, so the hold-off never pauses and the factory LFA is off when the car is at speed
  for k0 in range(0, 1000, 125):                                    # several phases of the cycle against the window
    t = np.arange(0, 100, 0.01); kph = np.r_[20 - 20 * np.cos(2 * np.pi * (t + k0 / 100) / 10), np.full(1500, 50.0)]
    sim, car = Sim(), FactoryLfa(state=0); sim.cc._cc_sp.mads.enabled = True
    paused = 0; st = []
    for k in kph:
      sim.step(v=k * KPH, lfa_state=car.state); car.step(int(sim.lkas_alt()["LFA_BUTTON"]))
      paused += sim.cc.lfa_hold_give_up > 0; st.append(car.state)
    starts = np.array(car.pulses)
    assert max(np.sum((starts >= s) & (starts < s + P.LFA_HOLD_OFF_WINDOW_FRAMES)) for s in starts) <= P.LFA_HOLD_OFF_MAX_PULSES
    assert paused == 0, k0                                          # the hold-off never paused
    assert all(x in (0, 3) for x in st[-1500 + 350:]), k0             # at 50 km/h: off (or releasing) within 3.5 s


def test_take_back_has_no_stored_step(on):
  """op -> factory LFA -> op with our command 6 deg off the wheel: while the factory LFA is active or releasing the
  request stays in the 72c band, so the MDPS gets no step when the relay resumes"""
  sim, car = Sim(), FactoryLfa(state=0); sim.cc._cc_sp.mads.enabled = True
  w = 1.0; tx, wh, st = [], [], []
  kph = [15.0] * 600 + [35.0] * 700
  for k in kph:
    s = car.state
    sim.step(v=k * KPH, cmd=7.0, wheel=w, lfa_state=s)
    a = sim.tx_angle(); tx.append(a); wh.append(w); st.append(s)
    car.step(int(sim.lkas_alt()["LFA_BUTTON"]))
    if s in (0, 1):
      w += (a - w) * 0.07                                           # relayed: the MDPS follows (~0.13 s)
  tx, wh, st = map(np.array, (tx, wh, st))
  act = np.flatnonzero(np.isin(st, (2, 3)))
  assert len(act) > 300 and st[-1] == 0
  assert np.all(np.abs(tx[act[20:]] - wh[act[20:]]) <= P.GW_FOLLOW_BAND_DEG + 0.05)
  after = act[-1] + 1
  assert abs(tx[after - 1] - wh[after - 1]) <= P.GW_FOLLOW_BAND_DEG + 0.05   # at the switch-over: within the band
  assert abs(tx[after] - wh[after]) <= P.GW_FOLLOW_BAND_DEG + 0.1          # (one frame of the exit taper)
  assert np.max(np.abs(np.diff(wh[after:]))) <= 0.1                  # the wheel never moves more than 10 deg/s


def test_telemetry_unchanged():
  # no new gateway bit: the handoff is read off the icon and the speed
  assert ccmod.GW_GAVE_UP == 1 << 7


def test_parking_mode_and_reverse_never_hand_off(on):
  # op leaves the wheel to the driver in its parking-mode latch and in / after reverse: no switch-on there, and an
  # active factory LFA is taken back
  sim, car = Sim(), FactoryLfa(state=0)
  sim.cc.parking_mode_active = True
  bits, _ = drive(sim, car, [8.0] * 600)
  assert bits.sum() == 0 and car.state == 0
  sim.cc.parking_mode_active = False
  drive(sim, car, [8.0] * 300)
  assert car.state == 2
  _, st = drive(sim, car, [3.0] * 300, gear='reverse')
  assert st[-1] == 0
  bits, _ = drive(sim, car, [5.0] * 600)                           # the crawl after reverse (below 10 km/h)
  assert bits.sum() == 0 and car.state == 0


def test_take_back_right_after_a_switch_on(on):
  # one switch-on ignored, the second taken, MADS off at once: the switch-off goes out after the 0.3 s confirm, not
  # after the retry wait
  sim, car = Sim(), FactoryLfa(state=0, ignore=True)
  drive(sim, car, [10.0] * 160)
  car.ignore = False
  for _ in range(400):
    sim.step(v=10.0 * KPH, lfa_state=car.state); car.step(int(sim.lkas_alt()["LFA_BUTTON"]))
    if car.state == 2:
      break
  assert car.state == 2
  _, st = drive(sim, car, [10.0] * 300, mads=False)
  assert np.sum(st == 2) <= 45
