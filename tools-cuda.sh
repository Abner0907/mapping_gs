#!/usr/bin/env bash
# Sourced by build.sh. Use an existing toolkit or unpack the local NVIDIA
# repository into the build tree, without installing drivers or changing /usr.
if [[ "${MAPPING_CUDA:-AUTO}" != OFF && -z "${CUDACXX:-}" ]]; then
    if command -v nvcc >/dev/null; then
        export CUDACXX="$(command -v nvcc)"
    elif [[ -x /usr/local/cuda/bin/nvcc ]]; then
        export CUDACXX=/usr/local/cuda/bin/nvcc
    elif [[ -d /var/cuda-repo-ubuntu2404-13-2-local ]]; then
        repo=/var/cuda-repo-ubuntu2404-13-2-local
        private="$PWD/build/cuda"
        mkdir -p "$private"
        for pkg in cuda-nvcc cuda-cccl cuda-cudart cuda-cudart-dev cuda-crt cuda-culibos cuda-culibos-dev cuda-driver-dev libnvvm; do
            for file in "$repo"/"$pkg"-13-2_*.deb; do
                if [[ -f "$file" && ! -f "$private/${file##*/}.ready" ]]; then
                    dpkg-deb --extract "$file" "$private"
                    touch "$private/${file##*/}.ready"
                fi
            done
        done
        export CUDACXX="$private/usr/local/cuda-13.2/bin/nvcc"
    fi
fi
