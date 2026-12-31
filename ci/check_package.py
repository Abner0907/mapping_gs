"""Exercise the packaged executable without the compiler's DLL search path."""
import json
import ntpath
import os
from pathlib import Path
import subprocess
import sys
import tempfile


def package_environment(source, *, windows):
    # os.environ normalizes Windows names to upper case. A plain dict loses
    # its case-insensitive lookup, including for SystemRoot and Path.
    env = {k.upper(): v for k, v in source.items()} if windows else dict(source)
    env["QT_QPA_PLATFORM"] = "offscreen"
    for name in ("GDAL_DATA", "PROJ_DATA", "PROJ_LIB", "QT_PLUGIN_PATH", "QT_QPA_PLATFORM_PLUGIN_PATH"):
        env.pop(name, None)
    if windows:
        root = env.get("SYSTEMROOT") or env.get("WINDIR")
        if not root or not ntpath.isabs(root):
            raise RuntimeError("Missing or invalid Windows system directory (SYSTEMROOT or WINDIR)")
        env["SYSTEMROOT"] = root
        env["PATH"] = ntpath.pathsep.join((ntpath.join(root, "System32"), root))
        env["QT_FORCE_STDERR_LOGGING"] = "1"
    return env


def main():
    exe = Path(sys.argv[1]).resolve(strict=True)
    version = Path("build/metadata/VERSION").read_text().strip()
    installed = exe.with_name("VERSION") if os.name == "nt" else exe.parents[1] / "share/doc/mapping-gs/VERSION"
    if installed.read_text().strip() != version:
        raise RuntimeError("The packaged VERSION differs from the build version")
    if os.getenv("GITHUB_REF_TYPE") == "tag" and version != os.environ["GITHUB_REF_NAME"]:
        raise RuntimeError("The build version differs from the Git tag")
    env = package_environment(os.environ, windows=os.name == "nt")
    with tempfile.TemporaryDirectory() as folder:
        def run(*args):
            print(f"Checking {exe.name} {args[0]}", flush=True)
            result = subprocess.run([exe, *args], env=env, cwd=folder, timeout=300,
                                    stdout=subprocess.PIPE if args[0] == "--version" else None)
            if result.returncode and os.name == "nt":
                raise RuntimeError(f"{args[0]} failed with Windows exit code 0x{result.returncode:08X}")
            result.check_returncode()
            return result.stdout

        actual = run("--version").decode("utf-8").strip()
        print(actual, flush=True)
        if actual != f"Mapping GS {version}":
            raise RuntimeError(f"Expected Mapping GS {version}, got {actual!r}")
        run("--check-languages")
        run("--sample", folder)
        reports = list(Path(folder).glob("survey-*/runs/*/quality.json"))
        if len(reports) != 1:
            raise RuntimeError(f"Expected one sample quality report, found {len(reports)}")
        report = reports[0]
        data = json.loads(report.read_text(encoding="utf-8"))
        model = report.parent / "3dgs/3dgs_ply/model.ply"
        if data.get("软件版本") != version:
            raise RuntimeError("Wrong software version in sample quality report")
        if not model.is_file() or model.stat().st_size == 0:
            raise RuntimeError("Sample 3DGS model is missing or empty")
        print(f"Verified Mapping GS {version} and sample 3DGS model ({model.stat().st_size} bytes)")


if __name__ == "__main__":
    main()
