# Offline verification kit

Everything needed to compare a new steering build with the build before, apart from the drives themselves.

| Part | Purpose |
|---|---|
| `fetch_extract.sh DRIVE` | rlogs of the log repository to 100 Hz archives (route_extract.py v31), raw data removed as it goes |
| `suite.sh TREE OUT N` | every phase test file as an own job, resumable; `OUT/done.txt` has the totals |
| `replay/` | open loop: two builds on the same recorded stretches, identity and hand ledger |
| `referee/` | closed loop: smoothness score by road class and curb test per bend |
| `line_uncertainty.py` | how wrong the lane centre is by the model's stated line uncertainty |

## From an empty machine

```
uv venv --python 3.12 venv && . venv/bin/activate
uv pip install numpy pycapnp pytest scipy zstandard tqdm pycryptodome cffi requests scons "setuptools<81" cython pyzmq psutil sympy Pillow \
  setproctitle sounddevice pyjwt json-rpc websocket-client pyserial tabulate smbus2 casadi libusb1 spidev hypothesis pyyaml sentry-sdk
git submodule update --init --depth 1 tinygrad_repo      # in the tree to test; put tinygrad_repo on the Python path
# list the drives of the log repository's drivelog/ folder, then run fetch_extract.sh for each, three at a time: about 55 min for 28 h, 2.2 GB
suite.sh TREE OUT 3                                      # about 1 h
```

Then `replay/README.md` (standard stretches, base outputs, about 6 min per arm) and `referee/README.md` (roads, fit, base run).
The tools read the tree under test from an argument or `TREE`; they do not depend on the branch they are stored in.

Two things that look like failures of a build and are not:

- `test_phase198.py::test_kill_is_the_build_before` compares internal states to the last bit; its stored value comes from Python 3.11
  (numpy 2.4). Python 3.12 sums floats differently in the last digit. The device runs 3.12: on 112,750 replayed frames request, bus angle,
  gain and active bit are the same under both. Run the digest tests with 3.11, everything else with 3.12.
- `test_model_ab.py` reads old commits: set `MODEL_AB_TREE` to a clone that has them (`git fetch --filter=blob:none --shallow-since=...`).

## Checks before a build is pushed

1. `suite.sh`: nothing failed.
2. Switch off against the build before: `replay/ident.py` equal on all stretches.
3. Switch on: `replay/ledger.py`, strict hand frames. A change of the hand handling: none above. A change of the steering request:
   not worse than the ripple of the same wheel shift in three phases.
4. `referee/score.py` and `curb.py` with seeds 0 / 1 / 2, delay, jump, slow, weak, push; the `held` set once at the end.
