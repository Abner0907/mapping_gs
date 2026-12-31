"""Make a relocatable MSVC/Qt package. Requires a VsDevCmd environment."""
import json
import os
from pathlib import Path
import shutil
import sys
import tempfile

import pefile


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


def binary_dependencies(binary):
    """Return required and delay-loaded DLLs, including forwarded exports."""
    with pefile.PE(str(binary), fast_load=True) as pe:
        pe.parse_data_directories(
            directories=[pefile.DIRECTORY_ENTRY[f"IMAGE_DIRECTORY_ENTRY_{table}"]
                         for table in ("IMPORT", "DELAY_IMPORT", "EXPORT")],
            import_dllnames_only=True, forwarded_exports_only=True)
        required = {item.dll.decode("ascii").lower()
                    for item in getattr(pe, "DIRECTORY_ENTRY_IMPORT", ())}
        delayed = {item.dll.decode("ascii").lower()
                   for item in getattr(pe, "DIRECTORY_ENTRY_DELAY_IMPORT", ())}
        # The conda BLAS shims only import KERNEL32. Their exports forward to
        # e.g. openblas.dll.dgesv_ or mkl_rt.3.dll.dgesv_, invisible to /dependents.
        exports = getattr(pe, "DIRECTORY_ENTRY_EXPORT", None)
        for symbol in getattr(exports, "symbols", ()):
            if symbol.forwarder:
                module, _, _ = symbol.forwarder.decode("ascii").lower().rpartition(".")
                required.add(module if module.endswith(".dll") else module + ".dll")
    return required, delayed


def copy_dependencies(sdk, out, entry):
    redist = Path(os.environ["VCToolsRedistDir"]) / "x64"
    system = Path(os.environ["SYSTEMROOT"]) / "System32"
    # Prefer runtimes from the same environment as Qt and OpenCV. Never
    # redistribute arbitrary files from PATH or the Windows installation.
    roots = [sdk / "bin", *sdk.glob("cmake/x64/vc*/bin"), sdk.parent,
             *redist.glob("Microsoft.VC*.CRT"), *redist.glob("Microsoft.VC*.OpenMP")]
    available = {}
    for root in roots:
        for dll in root.glob("*.dll"):
            available.setdefault(dll.name.lower(), dll)

    queue = [entry, *(out / "plugins").rglob("*.dll")]
    seen = set(queue)
    missing = set()
    while queue:
        binary = queue.pop()
        required, delayed = binary_dependencies(binary)
        for name in sorted(required | delayed):
            if name.startswith(("api-ms-", "ext-ms-")):
                continue
            source = available.get(name)
            if source:
                target = out / source.name
                if target not in seen:
                    shutil.copy2(source, target)
                    seen.add(target)
                    queue.append(target)
            elif name in required and not (system / name).is_file():
                missing.add(f"{binary.name} -> {name}")
    if missing:
        raise RuntimeError("Missing required Windows DLLs:\n" + "\n".join(sorted(missing)))
    print(f"Checked dependencies of {len(seen)} Windows binaries")


def check_opencv(sdk):
    # Exercise the real conda shims before spending time compiling the application.
    core, = (sdk / "bin").glob("opencv_core[0-9]*.dll")
    with tempfile.TemporaryDirectory() as folder:
        out = Path(folder)
        copy_dependencies(sdk, out, core)
        if not (out / "openblas.dll").is_file():
            raise RuntimeError("OpenCV's BLAS forwarders did not resolve to openblas.dll")
        print(f"Verified {core.name} and its OpenBLAS runtime")


def main():
    sdk = Path(sys.argv[1])
    if sys.argv[2:] == ["--check-opencv"]:
        check_opencv(sdk)
        return
    out = Path("stage/bin").resolve()
    copy_plugins(sdk, out)
    copy_dependencies(sdk, out, out / "mapping_gs.exe")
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
