from opendbc.car.chrysler.values import CAR as CHRYSLER
from opendbc.car.toyota.values import CAR as TOYOTA
from openpilot.sunnypilot.livedelay import helpers
from openpilot.sunnypilot.livedelay.helpers import get_model_lat_lead

WK2 = CHRYSLER.JEEP_GRAND_CHEROKEE_2019


def test_model_lat_lead_off():
  # no car has a model look-ahead now (the WK2's made the model wind and unwind in curves)
  for car in (WK2, CHRYSLER.JEEP_GRAND_CHEROKEE, TOYOTA.TOYOTA_RAV4, ""):
    for kph in (0., 50., 80., 120.):
      assert get_model_lat_lead(car, kph / 3.6) == 0.


def test_model_lat_lead_table(monkeypatch):
  # the mechanism, for a car with a table: linear between breakpoints, flat outside
  monkeypatch.setitem(helpers.MODEL_LAT_LEAD, str(WK2), ([80. / 3.6, 95. / 3.6], [0.12, 0.]))
  for kph, lead in ((0., 0.12), (80., 0.12), (87.5, 0.06), (95., 0.), (130., 0.)):
    assert abs(get_model_lat_lead(WK2, kph / 3.6) - lead) < 1e-9
