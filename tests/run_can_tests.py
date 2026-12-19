"""Host test for CAN topology: CAN1 = pitch DM4310 + 3 friction wheels, CAN2 = yaw + dial."""
from pathlib import Path
import subprocess
import tempfile

from run_launcher_tests import ROOT, STUBS, include_dirs

CAN_SOURCES = [
    "Shooter/Application/PID/PID.c",
    "Shooter/Hardware/DM4310/DM4310.c",
    "Shooter/Hardware/DM4310/DM4310_pitch.c",
    "Shooter/Hardware/DM6006/DM6006.c",
    "Shooter/Hardware/DJI3508/DJI3508.c",
    "Shooter/Hardware/CAN/can.c",
    "Shooter/Hardware/motor_init.c",
    "tests/test_can.c",
]


def main():
    with tempfile.TemporaryDirectory(prefix="shooter-can-") as folder:
        folder = Path(folder)
        for name, content in STUBS.items():
            # real can.h is used here (it needs stub fdcan.h only)
            if name == "can.h":
                continue
            (folder / name).write_text(content, encoding="utf-8")
        exe = folder / "can_test.exe"
        cmd = ["gcc", "-std=c99", "-O2", "-Wall", "-Wextra", "-Werror",
               "-I", str(folder)]
        for directory in include_dirs():
            cmd += ["-I", str(directory)]
        subprocess.run(cmd + [str(ROOT / s) for s in CAN_SOURCES] +
                       ["-lm", "-o", str(exe)], check=True, timeout=60)
        subprocess.run([str(exe)], check=True, timeout=30)


if __name__ == "__main__":
    main()
