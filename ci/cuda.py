"""Install only the CUDA build components into RUNNER_TEMP, without a driver."""
import hashlib
import os
from pathlib import Path
import shutil
import subprocess
import tempfile

# NVIDIA redistrib_12.9.1.json, pinned for both runners.
ROOT = "https://developer.download.nvidia.com/compute/cuda/redist"
COMPONENTS = [
    ("cuda_nvcc", "12.9.86",
     "7a1a5b652e5ef85c82b721d10672fc9a2dbaab44e9bd3c65a69517bf53998c35",
     "227b109663b5e57d2718bcabb24a4ba0d9d4e52d958e327dc476f7c28691be85"),
    ("cuda_cudart", "12.9.79",
     "1f6ad42d4f530b24bfa35894ccf6b7209d2354f59101fd62ec4a6192a184ce99",
     "179e9c43b0735ffe67207b3da556eb5a0c50f3047961882b7657d3b822d34ef8"),
    ("cuda_cccl", "12.9.27",
     "8b1a5095669e94f2f9afd7715533314d418179e9452be61e2fde4c82a3e542aa",
     "17aaa7c6b8f94a417d8f3261780b7e34b9cbdfab7513bce86768623b06aa28b5"),
]


def main():
    windows = os.name == "nt"
    platform = "windows-x86_64" if windows else "linux-x86_64"
    extension = "zip" if windows else "tar.xz"
    target = Path(os.environ["RUNNER_TEMP"]) / "cuda-12.9"
    target.mkdir(exist_ok=True)
    with tempfile.TemporaryDirectory() as tmp:
        for name, version, linux_hash, windows_hash in COMPONENTS:
            directory = f"{name}-{platform}-{version}-archive"
            archive = Path(tmp) / f"{directory}.{extension}"
            url = f"{ROOT}/{name}/{platform}/{archive.name}"
            subprocess.run(["curl", "-fsSL", "--retry", "3", url, "-o", archive], check=True)
            if hashlib.sha256(archive.read_bytes()).hexdigest() != (windows_hash if windows else linux_hash):
                raise RuntimeError(f"Unexpected checksum for {archive.name}")
            shutil.unpack_archive(archive, tmp)
            shutil.copytree(Path(tmp) / directory, target, dirs_exist_ok=True, symlinks=True)
    if not windows and not (target / "lib64").exists():
        (target / "lib64").symlink_to("lib", target_is_directory=True)
    nvcc = target / "bin" / ("nvcc.exe" if windows else "nvcc")
    subprocess.run([nvcc, "--version"], check=True)
    with open(os.environ["GITHUB_ENV"], "a", encoding="utf-8") as f:
        print(f"CUDACXX={nvcc}", f"CUDA_PATH={target}", f"CUDAToolkit_ROOT={target}", sep="\n", file=f)
    with open(os.environ["GITHUB_PATH"], "a", encoding="utf-8") as f:
        print(target / "bin", file=f)


if __name__ == "__main__":
    main()
