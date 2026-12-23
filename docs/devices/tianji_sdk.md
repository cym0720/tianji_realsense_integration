# Tianji SDK review

The requested repository is https://github.com/cynthia-you/TJ_FX_ROBOT_CONTRL_SDK on branch `master`, commit `8e6bbcd8ca85272e32f6214cc967b72161b85e5c`. The default `main` branch is different. The `master` branch includes Python and C++ robot-control SDKs and examples, including end-effector CAN and serial communication. These alone do not establish whether the M6S-CCS-696 V4.0 controller exposes a programmable camera trigger, its electrical characteristics, or trigger timing. Camera capture does not connect to or command the robot.

## Local installation

The upstream repository is checked out in `third_party/TJ_FX_ROBOT_CONTRL_SDK` as a separate shallow Git clone on `master`. Its Apache-2.0 license and upstream files remain in that directory. This project is not currently a Git repository; if it becomes one, decide whether to convert the nested checkout into a pinned submodule before committing.

The project `.venv` contains a `tianji_sdk.pth` pointing to that checkout, so `from SDK_PYTHON.fx_robot import Marvin_Robot, DCSS` works without changing the upstream repository or system libraries. If the project directory moves or the environment is rebuilt, regenerate the path from the project root:

```bash
.venv/bin/python - <<'PY'
import site
from pathlib import Path
sdk = Path('third_party/TJ_FX_ROBOT_CONTRL_SDK').resolve()
(Path(site.getsitepackages()[0]) / 'tianji_sdk.pth').write_text(str(sdk) + '\n', encoding='utf-8')
PY
```

Python import and loading the bundled x86-64 Linux control library have been checked; read-only SDK communication with the controller was subsequently tested. The repository provides `CommonConfig/ccs_m6_40.MvKDCfg`, but its match with the physical robot and controller protocol version must be verified before use. The upstream SDK requires only one matching configuration in its active configuration directory; do not select or overwrite robot configuration implicitly. The vendor documents a single SDK connection at a time and requires releasing it. A separate, temporary 32-bit C++ program was compiled on the controller and exercised real dual-arm drag with the user present. The project Python motion driver was later exercised on the real robot with one 2° excursion and return per joint; this limited test does not validate all safety and failure behavior.

Project-side adapter and verification status: [天机驱动说明](天机驱动说明.md). Controller C++ sources and build entry points are now under [`controller/`](../../controller). Earlier read-only hardware checks and service records are historical evidence only; they do not establish the controller's current deployment or service state. Verify that state on the controller before relying on it.
