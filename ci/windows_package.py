"""Make a relocatable MSVC/Qt package. Requires a VsDevCmd environment."""
import json
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys


def copy_plugins(sdk, out):
    plugins = next(sdk.rglob("qwindows.dll")).parents[1]
    for name in ("platforms/qwindows", "platforms/qoffscreen", "styles/*",
                 "imageformats/*", "tls/qschannelbackend", "tls/qcertonlybackend"):
        for dll in plugins.glob(name + ".dll"):
            dest = out / "plugins" / dll.relative_to(plugins)
            dest.parent.mkdir(exist_ok=True, parents=True)
            shutil.copy2(dll, dest)
    for plugin in ("qwindows.dll", "qoffscreen.dll"):
        if not (out / "plugins/platforms" / plugin).is_file():
            raise FileNotFoundError(plugin)
    (out / "translations").mkdir(exist_ok=True)
    for file in sdk.rglob("qtbase_*.qm"):
        shutil.copy2(file, out / "translations")
    (out / "qt.conf").write_text("[Paths]\nPrefix=.\nPlugins=plugins\nTranslations=translations\n")


def copy_dependencies(sdk, out):
    # Walk the actual PE imports, including plugins. Only redistribute DLLs
    # from the package manager and the release MSVC redistributable.
    redist = Path(os.environ["VCToolsRedistDir"]) / "x64"
    roots = [sdk / "bin", *redist.glob("Microsoft.VC*.CRT"), *redist.glob("Microsoft.VC*.OpenMP")]
    available = {p.name.lower(): p for root in roots for p in root.glob("*.dll")}
    queue = list(out.rglob("*.dll")) + [out / "mapping_gs.exe"]
    names = {p.name.lower() for p in queue}
    while queue:
        dll = queue.pop()
        lines = subprocess.check_output(["dumpbin", "/nologo", "/dependents", dll])
        for match in re.findall(rb"(?im)^[ \t]+([^ \t\r\n]+\.dll)[ \t\r]*$", lines):
            name = match.decode("ascii").lower()
            if name in names or name.startswith(("api-ms-", "ext-ms-")):
                continue
            if name not in available:
                # System components, GPU drivers and optional delay-load DLLs
                # are not redistributed. A clean-PATH smoke test follows.
                continue
            target = out / available[name].name
            shutil.copy2(available[name], target)
            names.add(name)
            queue.append(target)
    print(f"Packaged {len(names) - 1} DLLs")


def main():
    sdk = Path(sys.argv[1])
    out = Path("stage/bin").resolve()
    copy_plugins(sdk, out)
    copy_dependencies(sdk, out)
    for folder in ("proj", "gdal"):
        shutil.copytree(sdk / "share" / folder, out / "share" / folder, dirs_exist_ok=True)
    if not (out / "share/proj/proj.db").exists():
        raise FileNotFoundError("Missing PROJ database")
    shutil.copy2("README.md", out)
    shutil.copy2("build/metadata/VERSION", out)
    shutil.copy2("docs/LASzip-license.txt", out)
    for package in (sdk.parent / "conda-meta").glob("*.json"):
        meta = json.loads(package.read_text(encoding="utf-8"))
        # Preserve licenses from the extracted conda package cache when supplied.
        source = Path(meta.get("link", {}).get("source") or "") / "info/licenses"
        if source.is_dir():
            shutil.copytree(source, out / "licenses" / package.stem, dirs_exist_ok=True)
    version = (out / "VERSION").read_text().strip()
    Path("dist").mkdir(exist_ok=True)
    print(shutil.make_archive(f"dist/MappingGS-{version}-Windows-x64", "zip", out))


if __name__ == "__main__":
    main()
