"""Exercise the packaged executable without the compiler's DLL search path."""
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile


def main():
    exe = Path(sys.argv[1]).resolve(strict=True)
    version = Path("build/metadata/VERSION").read_text().strip()
    installed = exe.with_name("VERSION") if os.name == "nt" else exe.parents[1] / "share/doc/mapping-gs/VERSION"
    if installed.read_text().strip() != version:
        raise RuntimeError("The packaged VERSION differs from the build version")
    if os.getenv("GITHUB_REF_TYPE") == "tag" and version != os.environ["GITHUB_REF_NAME"]:
        raise RuntimeError("The build version differs from the Git tag")
    env = dict(os.environ, QT_QPA_PLATFORM="offscreen")
    for name in ("GDAL_DATA", "PROJ_DATA", "PROJ_LIB", "QT_PLUGIN_PATH", "QT_QPA_PLATFORM_PLUGIN_PATH"):
        env.pop(name, None)
    if os.name == "nt":
        system = Path(env["SystemRoot"])
        env["PATH"] = os.pathsep.join(map(str, (system / "System32", system)))
    with tempfile.TemporaryDirectory() as folder:
        def run(*args):
            return subprocess.run([exe, *args], check=True, env=env, cwd=folder, timeout=300,
                                  stdout=subprocess.PIPE).stdout.decode("utf-8").strip()

        actual = run("--version")
        print(actual)
        if actual != f"Mapping GS {version}":
            raise RuntimeError("Wrong executable version")
        run("--check-languages")
        run("--sample", folder)
        report, = Path(folder).glob("survey-*/runs/*/quality.json")
        data = json.loads(report.read_text(encoding="utf-8"))
        model = report.parent / "3dgs/3dgs_ply/model.ply"
        if data["软件版本"] != version or model.stat().st_size == 0:
            raise RuntimeError("Packaged application did not produce a valid sample")


if __name__ == "__main__":
    main()
