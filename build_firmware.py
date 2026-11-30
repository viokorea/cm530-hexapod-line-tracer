"""Build and package the CM-530 firmware with the ROBOTIS SDK and WinARM."""

import argparse
import os
from pathlib import Path
from shutil import copy2, copytree, ignore_patterns
from subprocess import run
from tempfile import TemporaryDirectory


def build(sdk: Path, winarm: Path, output: Path) -> None:
    tool_bins = (winarm / "bin", winarm / "utils" / "bin")
    make = tool_bins[1] / "make.exe"
    for required in (sdk / "Makefile", make, tool_bins[0] / "arm-eabi-gcc.exe"):
        if not required.is_file():
            raise SystemExit(f"Required build file is missing: {required}")

    source = Path(__file__).resolve().with_name("main_joint_test.c")
    environment = dict(os.environ)
    environment["PATH"] = os.pathsep.join([*map(str, tool_bins), environment["PATH"]])
    with TemporaryDirectory(prefix="cm530-build-") as directory:
        project = Path(directory) / "firmware"
        copytree(
            sdk,
            project,
            ignore=ignore_patterns("CM530.*", "*.o", ".metadata", ".project", ".cproject", ".settings"),
        )
        copy2(source, project / "APP" / "src" / "main.c")
        run([str(make), "CM530.bin"], cwd=project, env=environment, check=True)
        firmware = (project / "CM530.bin").read_bytes()

    reset_address = int.from_bytes(firmware[4:8], "little")
    app_address = 0x08003000
    if not (reset_address & 1 and app_address <= (reset_address & ~1) < app_address + len(firmware)):
        raise SystemExit("The firmware reset vector is outside the CM-530 application image.")

    output.mkdir(parents=True, exist_ok=True)
    checksum = sum(firmware) & 0xFF
    (output / "CM530.bin").write_bytes(firmware)
    upload = output / "CM530-upload.bin"
    upload.write_bytes(firmware + bytes([checksum]))
    print(f"Upload file: {upload} ({upload.stat().st_size} bytes, ByteSum {checksum:02X})")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--sdk", type=Path, required=True, help="Extracted CM-530 SDK's 01 LED directory")
    parser.add_argument("--winarm", type=Path, required=True, help="Extracted WinARM directory")
    parser.add_argument("--output", type=Path, default=Path("dist"), help="Directory for the two output files")
    args = parser.parse_args()
    build(args.sdk.resolve(), args.winarm.resolve(), args.output.resolve())


if __name__ == "__main__":
    main()
