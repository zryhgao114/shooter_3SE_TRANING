"""Exercise RM Studio board adapter (UART10) with the real protocol library and pitch DM4310 blocks."""
from pathlib import Path
import subprocess
import tempfile

from run_launcher_tests import ROOT, STUBS, include_dirs

C_SOURCES = [
    "Shooter/Application/PID/PID.c",
    "Shooter/Hardware/DM4310/DM4310.c",
    "Shooter/Hardware/DM4310/DM4310_pitch.c",
    "Shooter/Hardware/DM6006/DM6006.c",
    "Shooter/Hardware/DJI3508/DJI3508.c",
    "Shooter/Application/StateMachine/GymbaState/Gymba_state.c",
    "Shooter/Application/StateMachine/ShooterState/Shooter_state.c",
    "Shooter/Application/StateMachine/statemachine.c",
    "Shooter/Hardware/motor_init.c",
    "Shooter/Task/RM_Studio_task/RM_studio_task.c",
]


def run_mode(mode):
    with tempfile.TemporaryDirectory(prefix="shooter-studio-") as folder:
        folder = Path(folder)
        for name, content in STUBS.items():
            if name == "can.h":
                continue
            (folder / name).write_text(content, encoding="utf-8")
        cpp_sources = [ROOT / "Shooter/Application/RM_Studio/RM_Studio.cpp"]
        cpp_sources += sorted((ROOT / "Shooter/rm-studio-mcu-master/src").rglob("*.cpp"))
        cpp_sources += [ROOT / "tests/test_studio.cpp"]
        flags = ["-O2", "-Wall", "-Wextra", "-Werror", f"-DCOLLECET_FLAG={mode}",
                 "-ffunction-sections", "-fdata-sections", "-I", str(folder)]
        for directory in include_dirs():
            flags += ["-I", str(directory)]
        objects = []
        exe = folder / "studio_test.exe"

        def run_checked(cmd):
            result = subprocess.run(cmd, capture_output=True, text=True, timeout=90)
            if result.returncode != 0:
                lines = [ln for ln in (result.stderr or "").splitlines()
                         if "error" in ln.lower() or "undefined" in ln.lower()
                         or "multiple definition" in ln.lower()]
                print("\n".join(lines[:25]))
                raise SystemExit(result.returncode)

        for index, source in enumerate(C_SOURCES):
            obj = folder / f"c_{index}.o"
            run_checked(["gcc", "-std=c99", *flags, "-c", str(ROOT / source),
                         "-o", str(obj)])
            objects.append(obj)
        run_checked(["g++", "-std=c++17", *flags, *map(str, cpp_sources),
                     *map(str, objects), "-Wl,--gc-sections", "-lm", "-o", str(exe)])
        subprocess.run([str(exe)], check=True, timeout=30)


def main():
    for mode in (0, 1):
        run_mode(mode)


if __name__ == "__main__":
    main()
