"""i6n Phase 140 (audit boot-5): tell the driver, offroad, when the driving model is not the one the steering was tuned on.

The fork's steering (controlsd / the car controller) was tuned on EXPECTED_MODEL. A factory reset, a cleared cache or a
hash mismatch resets ModelManager_ActiveBundle and the car then drives on the build's default (CD210, stock runner) with
no notice; in the car there is no internet to download the bundle again. While the active runner is stock or the active
bundle is not EXPECTED_MODEL, the offroad alert Offroad_ModelNotTuned names the model that is active. It only informs:
a deliberate A/B with another bundle shows the same neutral line and nothing else changes (no engagement or model
choice is touched). Kill: MODEL_TUNED_ALERT = False (the key is never written, as before).
"""
from openpilot.cereal import custom
from openpilot.sunnypilot.models.model_name import DEFAULT_MODEL

MODEL_TUNED_ALERT = True
EXPECTED_MODEL = "OPM10V3"          # ModelManager_ActiveBundle internalName the steering was tuned on (MODELS.md §1)
ALERT_KEY = "Offroad_ModelNotTuned"


def model_not_tuned_text(bundle) -> str | None:
  """The alert's extra text for this active bundle (None = the tuned model is active: no alert)."""
  stock = bundle is None or bundle.runner == custom.ModelManagerSP.Runner.stock
  name = DEFAULT_MODEL if bundle is None else (str(bundle.internalName) or str(bundle.displayName) or "unknown")
  if not stock and name == EXPECTED_MODEL:
    return None
  if bundle is None:
    name = f"Default ({DEFAULT_MODEL})"
  return f"Driving model is {name}; steering was tuned on {EXPECTED_MODEL}."


class ModelTunedAlert:
  """Writes / clears the offroad alert when its text changes (the model manager calls update at 1 Hz)."""
  def __init__(self):
    self.last: str | None | bool = False   # False = nothing written yet this process

  def update(self, bundle) -> None:
    if not MODEL_TUNED_ALERT:
      return
    text = model_not_tuned_text(bundle)
    if text == self.last:
      return
    self.last = text   # before the write: a failing write is logged once (by the caller), not every second
    from openpilot.selfdrive.selfdrived.alertmanager import set_offroad_alert
    set_offroad_alert(ALERT_KEY, text is not None, text)
