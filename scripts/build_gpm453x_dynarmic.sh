#!/usr/bin/env bash
set -euo pipefail

# Build the pinned Dynarmic used by the GPM4530A Cortex-M4F backend without
# installing anything system-wide.  The maintained Azahar fork is used because
# the original merryhime repository is archived/unavailable to anonymous git.

repo_root=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
source_dir="$repo_root/build/gpm453x-dynarmic-src"
build_dir="$repo_root/build/gpm453x-dynarmic-build"
install_dir="$repo_root/build/gpm453x-dynarmic-install"
revision=e77b1ba0b7da7cbe93021b01a663acfe7c4dd516
url=https://github.com/azahar-emu/dynarmic.git

if [[ ! -d "$source_dir/.git" ]]; then
	git clone --filter=blob:none --no-checkout "$url" "$source_dir"
fi
git -C "$source_dir" fetch --depth=1 origin "$revision"
git -C "$source_dir" checkout --detach "$revision"
git -C "$source_dir" submodule update --init --recursive --depth=1

boost_args=()
if [[ ! -f /usr/include/boost/variant.hpp ]]; then
	boost_dir="$repo_root/build/gpm453x-boost"
	mkdir -p "$boost_dir/packages" "$boost_dir/root"
	if ! compgen -G "$boost_dir/packages/libboost*-dev_*.deb" >/dev/null; then
		(cd "$boost_dir/packages" && apt-get download libboost1.74-dev)
	fi
	boost_deb=$(compgen -G "$boost_dir/packages/libboost*-dev_*.deb" | head -n 1)
	dpkg-deb -x "$boost_deb" "$boost_dir/root"
	boost_args=(-DBOOST_ROOT="$boost_dir/root/usr" -DBoost_NO_SYSTEM_PATHS=ON)
fi

cmake -S "$source_dir" -B "$build_dir" \
	-DCMAKE_BUILD_TYPE=Release \
	-DDYNARMIC_FRONTENDS=A32 \
	-DDYNARMIC_TESTS=OFF \
	-DBUILD_TESTING=OFF \
	-DDYNARMIC_USE_LLVM=OFF \
	-DCMAKE_INSTALL_PREFIX="$install_dir" \
	"${boost_args[@]}"
cmake --build "$build_dir" -j"$(nproc)"
cmake --install "$build_dir"

# Dynarmic's public IR headers expose boost::variant, so make the standalone
# prefix self-contained when Boost came from the downloaded Debian package.
if [[ -n "${boost_dir:-}" && ! -d "$install_dir/include/boost" ]]; then
	cp -a "$boost_dir/root/usr/include/boost" "$install_dir/include/"
fi

# make does not track compiler-flag changes caused by DYNARMIC_ROOT.  Ensure
# the optional backend is rebuilt when the caller runs the printed command.
# armm.cpp chooses the default back end, so it has to be rebuilt as well.
touch "$repo_root/src/devices/cpu/armcortex/armmdynarmic.cpp" "$repo_root/src/devices/cpu/armcortex/armm.cpp"

printf 'Dynarmic ready. Build MAME with:\n  DYNARMIC_ROOT=%q make REGENIE=1 SUBTARGET=tvgames SOURCES=src/mame/tvgames/generalplus_gpm453x_nand.cpp -j%s\n' \
	"$install_dir" "$(nproc)"
