#!/usr/bin/env bash
# Add missing dependencies to an Ubuntu 24.04 / system ROS Jazzy workspace.
# Run before colcon build --symlink-install, including after a clean checkout.
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")"
root=$PWD
if [[ ! -f build/mpcc_deps/acados/lib/libacados.so ]]; then
    bash racing_stack/jsnd_mpc/scripts/build_acados.bash
fi

# Keep the host Python, ROS installation and racing_stack sources untouched.
prefix=$root/install/jsnd_deps
if [[ -f "$prefix/share/jsnd_deps/package.dsv" ]]; then
    echo "Workspace dependencies already installed in $prefix"
    exit 0
fi
mkdir -p build install
touch build/COLCON_IGNORE install/COLCON_IGNORE
work=$(mktemp -d "$root/build/jsnd_deps.XXXXXXXX")
trap 'rm -r -- "$work"' EXIT
cd "$work"
apt-get download ros-jazzy-tf-transformations ros-jazzy-foxglove-bridge \
    ros-jazzy-rosx-introspection python3-transforms3d python3-pybind11 \
    python3-pynput python3-evdev python3-xlib
for deb in ./*.deb; do
    dpkg-deb -x "$deb" "$work/prefix"
done

# Reuse system NumPy/SciPy/OpenCV. The README recommends quadprog 0.1.14
# for Python 3.12 in place of trajectory-planning-helpers' legacy pin.
# Use a separate destination so pip cannot update system packages.
/usr/bin/python3 -m pip install --no-deps --target "$work/prefix/python" \
    gymnasium==0.29.1 Farama-Notifications==0.0.4 cloudpickle==3.1.1 \
    pyglet==1.5.20 PyOpenGL==3.1.9 trajectory-planning-helpers==0.79 \
    quadprog==0.1.14 filterpy==1.4.5 numba==0.65.0 llvmlite==0.47.0 \
    coverage==7.10.6 casadi==3.7.2 tqdm==4.67.1 scikit-learn==1.5.2 \
    joblib==1.4.2 threadpoolctl==3.5.0 scikit-image==0.24.0 networkx==3.3 \
    imageio==2.36.1 tifffile==2024.12.12 lazy-loader==0.4 shapely==2.0.7 \
    'git+https://github.com/ForzaETH/CCMA.git@6b8a80e20e0dfda40b9fe60c7b839e086291b3d5'

cp -R "$root/racing_stack/race_utils/raycaster/range_libc" .
(
    cd range_libc/pywrapper
    PYTHONPATH="$work/prefix/usr/lib/python3/dist-packages" \
        /usr/bin/python3 setup.py build_ext --build-lib "$work/prefix/bindings"
)

# Register the local prefix with colcon's isolated install environment.
mv prefix/opt/ros/jazzy/{lib,include,share} prefix/
mkdir -p prefix/share/{colcon-core/packages,jsnd_deps}
touch prefix/share/colcon-core/packages/jsnd_deps
cat > prefix/share/jsnd_deps/package.dsv <<'DSV'
prepend-non-duplicate;AMENT_PREFIX_PATH;
prepend-non-duplicate;LD_LIBRARY_PATH;lib
prepend-non-duplicate;PYTHONPATH;usr/lib/python3/dist-packages;lib/python3.12/site-packages;python;bindings
DSV
mv -T prefix "$prefix"
