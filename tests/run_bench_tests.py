"""Link and exercise the real data-collection startup and worker on the host."""
import subprocess
import tempfile
from pathlib import Path

from run_launcher_tests import ROOT, include_dirs, write_stubs


def main():
    with tempfile.TemporaryDirectory(prefix="shooter-bench-") as folder:
        folder = Path(folder)
        write_stubs(folder)
        (folder / "usb_device.h").write_text(
            "void MX_USB_DEVICE_Init(void);\n", encoding="utf-8")
        exe = folder / "bench.exe"
        cmd = ["gcc", "-std=c99", "-O2", "-Wall", "-Wextra", "-Werror",
               "-DCOLLECET_FLAG=1", "-D__weak=__attribute__((weak))",
               "-I", str(folder)]
        for directory in include_dirs():
            cmd += ["-I", str(directory)]
        sources = ["Shooter/Task/task_init.c",
                   "Shooter/Data_Collect/Data_Collect.c",
                   "tests/test_bench.c"]
        subprocess.run(cmd + [str(ROOT / source) for source in sources] +
                       ["-lm", "-o", str(exe)], check=True, timeout=60)
        subprocess.run([str(exe)], check=True, timeout=30)


if __name__ == "__main__":
    main()
