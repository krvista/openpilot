"""Phase 96 (report §135): low-speed handoff to the factory LFA - switched off after route bb (§135.7) and removed in
Phase 170 (report §202). What stays is the hold-off it would have replaced below 20 km/h: the factory LFA is never
switched on at low speed, one that is on is switched off, and the hold-off pulses at standstill as before.
The car side is the FactoryLfa model of test_phase72."""
import numpy as np

from phase_tests.harness import Sim
from phase_tests.test_phase72 import FactoryLfa
import opendbc.car.hyundai.carcontroller as ccmod

KPH = 1 / 3.6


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


def test_low_speed_is_the_hold_off():
  # at 10 km/h the factory LFA is never switched on, and one that is on is switched off
  sim, car = Sim(), FactoryLfa(state=0)
  bits, _ = drive(sim, car, [10.0] * 3000)
  assert bits.sum() == 0 and car.state == 0
  sim, car = Sim(), FactoryLfa(state=2)
  drive(sim, car, [10.0] * 600)
  assert len(car.pulses) == 1 and car.state == 0


def test_hold_off_keeps_standstill_pulses():
  sim, car = Sim(), FactoryLfa(state=2)
  drive(sim, car, [0.0] * 600)
  assert len(car.pulses) == 1


def test_telemetry_unchanged():
  assert ccmod.GW_GAVE_UP == 1 << 7
