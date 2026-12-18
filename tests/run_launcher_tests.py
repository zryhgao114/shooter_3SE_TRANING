"""Regress current DM4310 pitch, gimbal, firing, and protection entry points."""
from pathlib import Path
import subprocess
import tempfile
import xml.etree.ElementTree as ET
from run_adrc_tests import STUBS, ROOT, PROJECT


def main():
    tree = ET.parse(PROJECT)
    includes = tree.find(".//Cads/VariousControls/IncludePath").text.split(";")
    directories = [(PROJECT.parent / p.replace("\\", "/")).resolve() for p in includes]
    sources = [
        "Shooter/Application/ADRC/adrc.c",
        "Shooter/Application/PID/PID.c",
        "Shooter/Hardware/DM4310/DM4310.c",
        "Shooter/Hardware/DM4310/DM4310_pitch.c",
        "Shooter/Hardware/DM6006/DM6006.c",
        "Shooter/Hardware/DJI3508/DJI3508.c",
        "Shooter/Application/StateMachine/GymbaState/Gymba_state.c",
        "Shooter/Application/StateMachine/ShooterState/Shooter_state.c",
        "Shooter/Application/StateMachine/statemachine.c",
        "tests/test_launcher.c",
    ]
    assert tree.find(".//File[FileName='DM4310_pitch.c']") is not None
    assert tree.find(".//File[FileName='adrc.c']") is not None
    with tempfile.TemporaryDirectory(prefix="shooter-launcher-") as folder:
        folder = Path(folder)
        stubs = dict(STUBS)
        stubs["FreeRTOS.h"] = stubs["FreeRTOS.h"].replace(
            "#endif", "#define pdPASS 1\n#define portTICK_PERIOD_MS 1U\n"
            "#define taskENTER_CRITICAL() ((void)0)\n"
            "#define taskEXIT_CRITICAL() ((void)0)\n#endif")
        stubs["task.h"] += "TickType_t xTaskGetTickCountFromISR(void);\n"
        for name, content in stubs.items():
            (folder / name).write_text(content, encoding="utf-8")
        exe = folder / "launcher.exe"
        cmd = ["gcc", "-std=c99", "-O2", "-Wall", "-Wextra", "-Werror",
               "-I", str(folder)]
        for directory in directories:
            cmd += ["-I", str(directory)]
        subprocess.run(cmd + [str(ROOT / s) for s in sources] +
                       ["-lm", "-o", str(exe)], check=True, timeout=30)
        subprocess.run([str(exe)], check=True, timeout=20)


if __name__ == "__main__":
    main()
