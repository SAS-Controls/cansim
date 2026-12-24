#!/bin/bash
# Force libstdc++ to the static MinGW archive. rustc emits -lstdc++ while the
# GNU driver is in -Bdynamic mode, which otherwise pulls in libstdc++-6.dll.
args=()
for arg in "$@"; do
    if [[ "$arg" == "-lstdc++" || "$arg" == "-Wl,-lstdc++" ]]; then
        args+=("-Wl,-Bstatic" "-lstdc++" "-Wl,-Bdynamic")
    else
        args+=("$arg")
    fi
done
exec x86_64-w64-mingw32-gcc "${args[@]}"
