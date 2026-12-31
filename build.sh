#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
# Ubuntu 24.04 can ship the Qt runtime without its CMake files. In this case
# use the matching Ubuntu headers privately without installing a package.
if ! pkg-config --exists Qt6Widgets && [[ -f .sdk/qt6-base-dev.deb ]]; then
    sdk="$PWD/build/qt-dev"
    arch="$(dpkg-architecture -qDEB_HOST_MULTIARCH)"
    runtime="/usr/lib/$arch"
    mkdir -p "$sdk"
    dpkg-deb --extract .sdk/qt6-base-dev.deb "$sdk"
    dpkg-deb --extract .sdk/qmake6.deb "$sdk"
    lib="$sdk/usr/lib/$arch"
    if test -e "$runtime/libQt6DBus.so.6"; then
        ln -sfn "$runtime/libQt6DBus.so.6" "$lib/libQt6DBus.so.6"
    else
        # Do not advertise an optional pkg-config dependency with a missing runtime.
        if [[ -f "$lib/pkgconfig/Qt6DBus.pc" ]]; then
            mv -f "$lib/pkgconfig/Qt6DBus.pc" "$lib/Qt6DBus.pc.disabled"
        fi
    fi
    for name in Core Gui Widgets Concurrent Network; do
        test -e "$runtime/libQt6$name.so.6"
        ln -sfn "$runtime/libQt6$name.so.6" "$lib/libQt6$name.so.6"
    done
    sed -i "s|^prefix=/usr$|prefix=$sdk/usr|" "$lib"/pkgconfig/Qt6*.pc
    export PKG_CONFIG_PATH="$lib/pkgconfig:${PKG_CONFIG_PATH:-}"
fi
if [[ -f .sdk/rtklib.deb && "$(uname -m)" == x86_64 ]]; then
    dpkg-deb --extract .sdk/rtklib.deb build/rtklib
    mkdir -p bin/rtk
    install -m 755 build/rtklib/usr/bin/{convbin,rnx2rtkp} bin/rtk/
fi
if [[ -f .sdk/openscenegraph.deb && "$(uname -m)" == x86_64 ]]; then
    # Keep the converter and its readers separate from Qt's runtime search path.
    for package in openscenegraph libopenscenegraph161 libopenthreads21; do
        dpkg-deb --extract ".sdk/$package.deb" build/osg
        install -Dm644 "build/osg/usr/share/doc/$package/copyright" "bin/osg/usr/share/doc/$package/copyright"
    done
    install -Dm755 build/osg/usr/bin/osgconv bin/osg/usr/bin/osgconv
    lib=usr/lib/x86_64-linux-gnu
    for f in "build/osg/$lib"/{libosg{,DB,Viewer,Util,GA,Text}.so.161,libOpenThreads.so.21,osgPlugins-3.6.5/osgdb_{osg,serializers_osg,ply}.so}; do
        install -Dm644 "$f" "bin/osg/${f#build/osg/}"
    done
fi
# Optional official TSDK release. Keep its private dependencies in a
# dedicated utility directory, outside the main program's library path.
if [[ -f .sdk/dji_thermal_sdk_v1.9_20260526.zip && "$(uname -m)" == x86_64 ]]; then
    zip=.sdk/dji_thermal_sdk_v1.9_20260526.zip
    echo "9345dc8d403ecc413c212e545d690b8bc843b3189157f3687bddd1c38e1d76eb  $zip" | sha256sum --check
    for out in build/thermal bin/thermal; do
        mkdir -p "$out"
        dir=dji_thermal_sdk_v1.9_20260526
        util="$dir/utility/bin/linux/release_x64"
        unzip -joq "$zip" "$util/dji_irp" "$util/*.so*" "$util/libv_list.ini" "$dir/License.txt" "$dir/Readme.md" -d "$out"
        chmod u+x "$out/dji_irp"
    done
fi
source ./tools-cuda.sh
cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Release -DMAPPING_CUDA="${MAPPING_CUDA:-AUTO}" "$@"
cmake --build build --parallel "${JOBS:-4}"
ctest --test-dir build --output-on-failure
cmake --install build --prefix "$PWD"

