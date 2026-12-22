# UR5_plateform

PyQt6 desktop application that drives a UR5e robot arm (through `ur_rtde`) and reads a 6-axis SRI M8128 loadcell over TCP. It is used for aerodynamic testing of aircraft scale models in a wind tunnel. The robot sets the model's attitude in slow steps while the loadcell measures forces and moments; the app also calibrates the loadcell (gravity compensation), measures the model's inertia, records everything to CSV, and processes the recordings into aerodynamic coefficients and inertia results.

It is an internal tool of a single university research lab: a handful of users, one robot and one loadcell, each user running the app on their own computer. There is no public API to keep stable and no external users to support. The users are researchers running experiments, so correct measurements and safe robot motion matter more than features.

## Before you change anything

- Read the "Développement" section of `README.md`: setup, tests, mandatory checks and conventions.
- Read `docs/design/threading-refactor.md` before touching threads, sequences, the RTDE connection, the loadcell worker or the live display.
- Code, comments, UI text and the README are in French. Keep writing them in French.

## Every change must

- be formatted with ruff: `uv run ruff format`;
- pass `uv run ruff check` and `uv run pyrefly check` with no errors;
- pass the full test suite: `uv run pytest`.

A bug fix comes with a test that fails without the fix.

## Hardware

Never run anything that connects to the real robot or loadcell (lab network `192.168.88.x`), and do not launch the application against them. The tests need no hardware: Qt runs offscreen and the robot and loadcell are simulated (`tests/fakes.py`, `tests/fake_m8128.py`). Testing on the platform is done by a person, at the robot, with the emergency stop at hand; say so when a change needs it (sequences, robot commands, loadcell communication).

Code that moves the robot is safety-critical. Keep the existing safeguards (`rtde_lock` around every RTDE control call, safety-limit checks before moves, timeouts in sequences) and be conservative: prefer refusing a move to sending a doubtful one.

## Practical notes

- Python 3.12, pinned in `pyproject.toml`: the latest version `ur_rtde` supports. `uv sync` sets everything up.
- `Old version/` holds archived scripts: not maintained, excluded from the checks, do not edit.
