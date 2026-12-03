# Fairino + airo-mono sample app

This folder contains two example scripts to control a Fairino arm through the `airo-robots` package from `airo-mono`.

- `hello_fairino.py`:
  - More robust example with extra diagnostics, retries, and controller-state reporting.
  - Good for debugging setup/controller issues.
- `hello_fairino_minimal.py`:
  - Small clean example using the library API directly.
  - Good starting point for your own application code.

## 1) Prerequisites

- Linux machine with network access to the Fairino controller
- Fairino robot/controller configured and reachable by IP
- Python 3.10+ (3.12 recommended)
- `uv` installed: https://docs.astral.sh/uv/getting-started/installation/

## 2) Create and activate a virtual environment with uv

From this folder:

```bash
cd /path/to/airo-mono-fairino-test
uv venv --python 3.12
source .venv/bin/activate
```

## 3) Install Fairino Python SDK (vendor library)

The Fairino SDK is not on PyPI, so install it manually.

1. Download the Python SDK zip from Fairino docs:
   https://fairino-doc-en.readthedocs.io/latest/download.html#python-sdk
2. Unzip it into `~/bin` (recommended), for example:

```bash
mkdir -p "$HOME/bin"
cd "$HOME/bin"
unzip /path/to/fairino-python-sdk.zip
```

After unzipping, the SDK path should look like this (example):
`$HOME/bin/fairino-python-sdk-main/linux`

3. Make that path importable inside your venv by adding a `.pth` file to the active venv's `site-packages`.

The exact `site-packages` path depends on your Python version and environment location, so discover it dynamically:

Use the venv interpreter explicitly so you always target the correct environment:

```bash
VENV_PYTHON="$(pwd)/.venv/bin/python"
SITE_PACKAGES="$($VENV_PYTHON -c 'import site; print(site.getsitepackages()[0])')"
SDK_ROOT="$HOME/bin/fairino-python-sdk-main/linux"
printf "%s\n" "$SDK_ROOT" > "$SITE_PACKAGES/fairino_sdk.pth"
```

Optional check that the `.pth` file was written where expected:

```bash
ls -l "$SITE_PACKAGES/fairino_sdk.pth"
```

4. Quick check:

```bash
$VENV_PYTHON -c "import fairino; print('fairino import OK')"
```

If the import still fails, verify that `SDK_ROOT` contains a `fairino` folder.

## 4) Install airo-mono packages with pip (using uv pip)

You have two good options.

### Option A: Install from PyPI (simple)

```bash
uv pip install airo-typing airo-spatial-algebra airo-robots
```

### Option B: Install from your local airo-mono clone (editable)

Use this if you want to test against a local clone of `airo-mono`:

```bash
AIRO_MONO_DIR=/path/to/airo-mono
uv pip install \
  -e "$AIRO_MONO_DIR/airo-typing" \
  -e "$AIRO_MONO_DIR/airo-spatial-algebra" \
  -e "$AIRO_MONO_DIR/airo-robots"
```

## 5) Run the examples

### A) Robust example (`hello_fairino.py`)

Read-only mode (connect + print state, no motion):

```bash
python hello_fairino.py --ip-address 192.168.58.2
```

Motion test:

```bash
python hello_fairino.py --ip-address 192.168.58.2 --do-motion
```

Jog a specific joint with larger motion:

```bash
python hello_fairino.py --ip-address 192.168.58.2 --do-motion --joint-index 4 --joint-delta-deg 20
```

### B) Minimal example (`hello_fairino_minimal.py`)

Read-only mode:

```bash
python hello_fairino_minimal.py --ip-address 192.168.58.2
```

Simple motion:

```bash
python hello_fairino_minimal.py --ip-address 192.168.58.2 --do-motion
```

Recommended motion command on controllers that keep stale fault state:

```bash
python hello_fairino_minimal.py --ip-address 192.168.58.2 --do-motion --joint-index 4 --joint-delta-deg 10 --joint-speed 0.2 --reset-before-motion
```

### C) Physical API test suite (`fairino_physical_tests.py`)

This script runs hardware-level checks for multiple API calls with PASS/FAIL output.

Run the default suite:

```bash
python fairino_physical_tests.py --ip-address 192.168.58.2 --reset-before-motion
```

Run selected tests only:

```bash
python fairino_physical_tests.py --ip-address 192.168.58.2 --tests state,fkik,joint --joint-index 4 --joint-delta-deg 10 --joint-speed 0.2 --reset-before-motion
```

Run with freedrive test included:

```bash
python fairino_physical_tests.py --ip-address 192.168.58.2 --tests state,freedrive --freedrive-seconds 8
```

Available tests:

- `state`: read joints + TCP pose
- `joint`: joint-space jog and return
- `linear`: linear TCP jog in +Z and return
- `fkik`: forward/inverse kinematics consistency check
- `freedrive`: enter/exit drag-teach mode
- `payload`: payload API call sanity test
- `tcp-offset`: TCP offset API call sanity test

## 6) Safety notes

- Clear the robot workspace before any motion.
- Start with low speed (`--joint-speed 0.1` to `0.2`).
- Ensure E-stop access and controller readiness.
- The script does not perform advanced collision checking.

## 7) Troubleshooting

- `ImportError: No module named fairino`
  - The vendor SDK path is not on Python path; verify the `.pth` file in your active venv.
- Cannot connect to robot
  - Verify IP address, network routing, and controller state.
- Motion command times out
  - Reduce speed, verify robot mode/state, and test with smaller motions.
- `MoveJ returned error code 14` or `154`
  - Try `--reset-before-motion` on the minimal example.
  - Ensure the controller is in the correct remote/auto mode and no stale alarms are active.
- Intermittent motion-related failures during physical tests
  - Re-run with `--reset-before-motion` and a lower `--joint-speed`.
  - Run one test at a time with `--tests state` or `--tests joint` to isolate the failing API call.
