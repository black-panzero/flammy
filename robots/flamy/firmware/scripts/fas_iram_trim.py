"""PlatformIO pre-build script (classic ESP32 envs only).

Why: on the classic ESP32, Arduino-ESP32 3.3 + Wi-Fi + the BT controller (33 KB of IRAM)
+ FastAccelStepper 2.0.1 overflow iram0 by ~1 KB.

What: FastAccelStepper allocates steppers RMT-first (8 RMT channels on ESP32), so Flamy's two
steppers always run on RMT and the library's I2S stepper driver is never initialised — its
ISRs are never registered. Its functions therefore do not need IRAM. This script removes
IRAM_ATTR from the I2S driver files only, moving ~1.5 KB to flash. RMT/MCPWM ISRs are untouched.

Idempotent; re-applied automatically after a fresh `pio pkg install`.
"""
import os
import re

Import("env")  # noqa: F821  (provided by PlatformIO/SCons)

I2S_FILES = ("i2s_fill.cpp", "i2s_manager.cpp", "StepperISR_esp32_i2s.cpp")


def _patch(libdeps_dir: str) -> None:
    root = os.path.join(libdeps_dir, "FastAccelStepper", "src", "pd_esp32")
    if not os.path.isdir(root):
        return
    for name in I2S_FILES:
        path = os.path.join(root, name)
        if not os.path.isfile(path):
            continue
        with open(path, encoding="utf-8") as f:
            src = f.read()
        new = re.sub(r"\bIRAM_ATTR\s+", "", src)
        if new != src:
            with open(path, "w", encoding="utf-8") as f:
                f.write(new)
            print(f"[fas_iram_trim] moved I2S code out of IRAM: {name}")


_patch(env.subst("$PROJECT_LIBDEPS_DIR/$PIOENV"))  # noqa: F821
