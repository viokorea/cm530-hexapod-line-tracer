"""Build and package the CM-530 firmware with the ROBOTIS SDK and WinARM."""

import argparse
from hashlib import sha256
import os
from pathlib import Path
from shutil import copy2, copyfileobj, copytree, ignore_patterns
from subprocess import run
from tempfile import NamedTemporaryFile, TemporaryDirectory
from urllib.error import URLError
from urllib.request import urlopen
from zipfile import ZipFile


ROBOTIS_DOWNLOADS = "https://robotis.s3.ap-northeast-2.amazonaws.com/support"
LAP_PROFILES = {
    "lap-base": (0, 32, 70, 70),
    "lap-low-home": (-12, 32, 70, 70),
    "lap-fast": (0, 30, 60, 65),
    "lap-low-home-final": (-12, 32, 70, 70),
    "lap-low-long": (-28, 36, 70, 65),
    "lap-extreme-116": (-116, 36, 70, 65),
    "lap-b-ir-spin": (-12, 32, 70, 70),
}
# HOME, stride, lift/land/settle ms, correction/pivot ticks, optical center spacing mm.
LEADERBOARD_PROFILES = {
    "lap-r1-long-36-auto": (0, 36, 60, 65, 15, 18, 48, 26),
    "lap-r2-long-soft-auto": (-12, 36, 70, 70, 15, 12, 56, 18),
    "lap-r3-b-36-auto": (-12, 36, 70, 70, 25, 18, 56, 22),
}
LAP_PROFILES.update({name: values[:4] for name, values in LEADERBOARD_PROFILES.items()})
FIELD_PROBE_PROFILE = "lap-r1-field-probe"
LAP_PROFILES[FIELD_PROBE_PROFILE] = LEADERBOARD_PROFILES["lap-r1-long-36-auto"][:4]
STRAIGHT_PROBE_PROFILE = "lap-b-straight-guard"
LAP_PROFILES[STRAIGHT_PROBE_PROFILE] = LAP_PROFILES["lap-b-ir-spin"]
FIXED_IR_PROFILE = "lap-b-straight-guard-fixed-ir"
LAP_PROFILES[FIXED_IR_PROFILE] = LAP_PROFILES[STRAIGHT_PROBE_PROFILE]
TUNABLE_IR_PROFILE = "lap-b-straight-guard-tune"
LAP_PROFILES[TUNABLE_IR_PROFILE] = LAP_PROFILES[FIXED_IR_PROFILE]
ADAPTIVE_IR_PROFILE = "lap-b-straight-guard-adaptive"
LAP_PROFILES[ADAPTIVE_IR_PROFILE] = LAP_PROFILES[TUNABLE_IR_PROFILE]
CORNER_RETRY_PROFILE = "lap-b-straight-guard-corner"
LAP_PROFILES[CORNER_RETRY_PROFILE] = LAP_PROFILES[ADAPTIVE_IR_PROFILE]
CORNER_SCAN_PROFILE = "lap-b-straight-guard-corner-scan"
LAP_PROFILES[CORNER_SCAN_PROFILE] = LAP_PROFILES[CORNER_RETRY_PROFILE]
LAP_AUTOSTART_PROFILES = {
    "lap-base-auto": "lap-base",
    "lap-low-home-auto": "lap-low-home-final",
    "lap-fast-auto": "lap-fast",
    "lap-low-long-auto": "lap-low-long",
}
SDK_ARCHIVE = (
    "embeddec_c(cm530_v1_02).zip",
    f"{ROBOTIS_DOWNLOADS}/ko/baggage_files/embeded_c/embeddec_c%28cm530_v1_02%29.zip",
    "2f996cdd2e09c00d6cdb7070f704d783903894dd0386769fec7cd1928adaef8f",
)
WINARM_ARCHIVE = (
    "WinARM_20080331_testing.zip",
    f"{ROBOTIS_DOWNLOADS}/en/software/embeded_c/WinARM_20080331_testing.zip",
    "b4224bc65d845ebc1178f16d41a6f961384203878c94d6d2e0e58cb1ddc706ba",
)
MSYS_ARCHIVE = (
    "msys-1.0-vista64.zip",
    "https://www.madwizard.org/download/electronics/msys-1.0-vista64.zip",
    "a457a9989bcbde4a3eea0b3c140f7f308df80254cc7cddb54e0ca3e07bf57d9c",
)


def digest(path: Path) -> str:
    result = sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            result.update(chunk)
    return result.hexdigest()


def download(archive: tuple[str, str, str], cache: Path) -> Path:
    name, url, expected = archive
    cache.mkdir(parents=True, exist_ok=True)
    destination = cache / name
    if destination.is_file() and digest(destination) == expected:
        return destination

    print(f"Downloading {name}", flush=True)
    staging = NamedTemporaryFile(dir=cache, delete=False)
    temporary = Path(staging.name)
    try:
        with staging, urlopen(url, timeout=60) as response:
            copyfileobj(response, staging)
        if digest(temporary) != expected:
            raise SystemExit(f"SHA-256 mismatch for {name}; check the vendor archive before using it.")
        temporary.replace(destination)
    except URLError as error:
        raise SystemExit(f"Could not download {name}: {error.reason}") from error
    finally:
        temporary.unlink(missing_ok=True)
    return destination


def extract(archive_path: Path, directory: Path, include: tuple[str, ...]) -> None:
    with ZipFile(archive_path) as archive:
        for entry in archive.infolist():
            # Some directory entries in the legacy SDK use DOS attributes and
            # have no trailing slash.
            if entry.is_dir() or entry.external_attr & 0x10:
                continue
            if entry.filename.startswith(include):
                archive.extract(entry, directory)


def get_sdk(cache: Path, directory: Path) -> Path:
    extract(
        download(SDK_ARCHIVE, cache),
        directory,
        ("01 LED/APP/", "01 LED/stm32f10x_lib/", "01 LED/Makefile",
         "01 LED/stm32.ld", "01 LED/stm32f10x_conf.h"),
    )
    return directory / "01 LED"


def get_winarm(cache: Path, directory: Path) -> Path:
    extract(download(WINARM_ARCHIVE, cache), directory, ("WinARM/",))
    winarm = directory / "WinARM"
    extract(download(MSYS_ARCHIVE, cache), winarm / "utils" / "bin", ("msys-1.0.dll",))
    return winarm


def build(sdk: Path, winarm: Path, output: Path, profile: str) -> None:
    tool_bins = (winarm / "bin", winarm / "utils" / "bin")
    make = tool_bins[1] / "make.exe"
    for required in (sdk / "Makefile", make, tool_bins[0] / "arm-eabi-gcc.exe"):
        if not required.is_file():
            raise SystemExit(f"Required build file is missing: {required}")

    source = Path(__file__).resolve().with_name("main_joint_test.c")
    lap_profile = LAP_AUTOSTART_PROFILES.get(profile, profile)
    environment = dict(os.environ)
    environment["PATH"] = os.pathsep.join([*map(str, tool_bins), environment["PATH"]])
    with TemporaryDirectory(prefix="cm530-build-") as directory:
        project = Path(directory) / "firmware"
        copytree(
            sdk,
            project,
            ignore=ignore_patterns("CM530.*", "*.o", ".metadata", ".project", ".cproject", ".settings"),
        )
        main_source = project / "APP" / "src" / "main.c"
        if profile == "e2-cma":
            main_source.write_bytes(b"#define CM530_E2_CMA 1\n" + source.read_bytes())
        elif lap_profile in ("v16-sweep", "v16-autostart", "v16-land-retry", "v16-residual-43", *LAP_PROFILES):
            defines = b"#define CM530_V16_SWEEP 1\n"
            if lap_profile in ("v16-land-retry", "v16-residual-43", *LAP_PROFILES):
                defines += b"#define CM530_V16_LAND_RETRY 1\n"
            if profile == "v16-residual-43" or lap_profile in LAP_PROFILES:
                defines += b"#define CM530_V16_RESIDUAL 1\n"
                copy2(source.with_name("v16_residual_43.inc"), main_source.with_name("v16_residual_43.inc"))
            if lap_profile in LAP_PROFILES:
                home, stride, lift, land = LAP_PROFILES[lap_profile]
                defines += (
                    f'#define CM530_LAP_CANDIDATE "{profile}"\n'
                    f"#define CM530_LAP_HOME_OFFSET ({home})\n"
                    f"#define CM530_LAP_STRIDE {stride}\n"
                    f"#define CM530_LAP_LIFT_WAIT_MS {lift}\n"
                    f"#define CM530_LAP_LAND_WAIT_MS {land}\n"
                ).encode("ascii")
            if lap_profile in ("lap-low-home-final", "lap-low-long", "lap-extreme-116", "lap-b-ir-spin",
                               STRAIGHT_PROBE_PROFILE):
                defines += b"#define CM530_LAP_FINAL_IR 1\n"
            ranked_profile = "lap-r1-long-36-auto" if lap_profile == FIELD_PROBE_PROFILE else lap_profile
            if ranked_profile in LEADERBOARD_PROFILES:
                settle, correction, pivot, gap = LEADERBOARD_PROFILES[ranked_profile][4:]
                defines += (
                    "#define CM530_LAP_FINAL_IR 1\n"
                    f"#define CM530_LAP_FOLLOW_SETTLE_MS {settle}U\n"
                    f"#define TRACK_MAX_CORRECTION {correction}\n"
                    f"#define TRACK_CORNER_TRAVEL {pivot}\n"
                    f"#define CM530_LAP_IR_SPACING_MM {gap}U\n"
                ).encode("ascii")
            if lap_profile in ("lap-b-ir-spin", FIELD_PROBE_PROFILE, STRAIGHT_PROBE_PROFILE, FIXED_IR_PROFILE,
                               TUNABLE_IR_PROFILE, ADAPTIVE_IR_PROFILE, CORNER_RETRY_PROFILE, CORNER_SCAN_PROFILE):
                defines += b"#define CM530_LAP_IR_SPIN 1\n"
            if lap_profile in (FIELD_PROBE_PROFILE, STRAIGHT_PROBE_PROFILE, FIXED_IR_PROFILE, TUNABLE_IR_PROFILE,
                               ADAPTIVE_IR_PROFILE, CORNER_RETRY_PROFILE, CORNER_SCAN_PROFILE):
                defines += b"#define CM530_STRAIGHT_GUARD 1\n"
            if lap_profile in (FIXED_IR_PROFILE, TUNABLE_IR_PROFILE, ADAPTIVE_IR_PROFILE,
                               CORNER_RETRY_PROFILE, CORNER_SCAN_PROFILE):
                defines += b"#define CM530_IR_SWEEP_CALIBRATION 1\n"
            if lap_profile in (TUNABLE_IR_PROFILE, ADAPTIVE_IR_PROFILE, CORNER_RETRY_PROFILE, CORNER_SCAN_PROFILE):
                defines += b"#define CM530_TRACK_TUNABLE_DEADBAND 1\n"
            if lap_profile in (ADAPTIVE_IR_PROFILE, CORNER_RETRY_PROFILE, CORNER_SCAN_PROFILE):
                defines += b"#define CM530_TRACK_ADAPTIVE_FOLLOW 1\n"
            if lap_profile in (CORNER_RETRY_PROFILE, CORNER_SCAN_PROFILE):
                defines += b"#define CM530_TRACK_QUICK_RELOSS 1\n"
            if lap_profile == CORNER_SCAN_PROFILE:
                defines += b"#define CM530_TRACK_CORNER_SCAN 1\n"
            if lap_profile == FIELD_PROBE_PROFILE:
                defines += b"#define CM530_FIELD_PROBE 1\n"
            if profile == "v16-autostart" or profile in LAP_AUTOSTART_PROFILES or profile in LEADERBOARD_PROFILES:
                defines += b"#define CM530_V16_AUTOSTART 1\n"
            main_source.write_bytes(defines + source.read_bytes())
        elif profile in ("lab-cal", "lab-readonly", "lab02"):
            defines = b"#define CM530_LAB_CAL 1\n"
            if profile == "lab02":
                defines += b"#define CM530_LAB02 1\n"
            if profile == "lab-readonly":
                defines += b"#define CM530_LAB_READONLY 1\n"
            main_source.write_bytes(defines + source.read_bytes())
            copy2(source.with_name("lab_calibration.inc"), main_source.with_name("lab_calibration.inc"))
        else:
            copy2(source, main_source)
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
    print(f"Upload file ({profile}): {upload} ({upload.stat().st_size} bytes, ByteSum {checksum:02X})")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--sdk", type=Path, help="Use an existing extracted SDK's 01 LED directory")
    parser.add_argument("--winarm", type=Path, help="Use an existing extracted WinARM directory")
    parser.add_argument("--cache", type=Path, default=Path(".deps"), help="Download cache directory")
    parser.add_argument("--output", type=Path, default=Path("dist"), help="Directory for the two output files")
    parser.add_argument("--profile", choices=("v16", "v16-sweep", "v16-autostart", "v16-land-retry",
                                              "v16-residual-43", *LAP_PROFILES, *LAP_AUTOSTART_PROFILES,
                                              "e2-cma", "lab-cal",
                                              "lab-readonly", "lab02"), default="v16",
                        help="Select baseline, v16 sweep retry, fixed E2 gait, or a lab profile")
    args = parser.parse_args()
    if os.name != "nt":
        parser.error("the pinned WinARM toolchain runs on Windows; see Releases for the ready-to-upload bin")
    with TemporaryDirectory(prefix="cm530-deps-") as directory:
        workspace = Path(directory)
        cache = args.cache.resolve()
        sdk = args.sdk.resolve() if args.sdk else get_sdk(cache, workspace)
        winarm = args.winarm.resolve() if args.winarm else get_winarm(cache, workspace)
        build(sdk, winarm, args.output.resolve(), args.profile)


if __name__ == "__main__":
    main()
