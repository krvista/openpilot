from opendbc.car.chrysler.values import CAR as CHRYSLER
from opendbc.car.toyota.values import CAR as TOYOTA
from openpilot.sunnypilot.livedelay.helpers import get_model_lat_lead

WK2 = CHRYSLER.JEEP_GRAND_CHEROKEE_2019


def test_model_lat_lead_only_for_listed_cars():
  assert get_model_lat_lead(WK2, 20.) == 0.12
  assert get_model_lat_lead(CHRYSLER.JEEP_GRAND_CHEROKEE, 20.) == 0.
  assert get_model_lat_lead(TOYOTA.TOYOTA_RAV4, 20.) == 0.
  assert get_model_lat_lead("", 20.) == 0.


def test_model_lat_lead_by_speed():
  # 0.24 s up to 56 km/h, down to 0.12 s at 66, held to 80, none from 95 km/h; linear in between
  for kph, lead in ((0., 0.24), (48., 0.24), (56., 0.24), (61., 0.18), (66., 0.12), (72., 0.12), (80., 0.12), (87.5, 0.06),
                    (95., 0.), (130., 0.)):
    assert abs(get_model_lat_lead(WK2, kph / 3.6) - lead) < 1e-9
  leads = [get_model_lat_lead(WK2, v / 10.) for v in range(400)]
  assert all(a >= b for a, b in zip(leads, leads[1:], strict=False))
