#!/usr/bin/env bash
# Build the self-contained real-flight CTBR runtime for our-IPC:
#   1) Nokov-only liblibmotioncapture.so (avoids NatNet/Nokov ClientCore SIGSEGV on exit)
#   2) libctbr_entry_transport.so (v27: 65536-event trace ring + v25 mocap quarantine resync)
#   3) patched crazyswarm_server (v23-v27 tolerance, $ORIGIN RUNPATH, zero NatNet, zero src/IPC paths)
#
# Offline build only: opens no radio, calls no ARM/hardware services.
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
BUILD_DIR="$SCRIPT_DIR/build"
MOCAP_BUILD_DIR="$BUILD_DIR/mocap_build"
CRAZYSWARM_WS="${CRAZYSWARM_WS:-/home/nan/crazyswarm/ros_ws}"
ROS_DIR="${ROS_DIR:-/opt/ros/noetic}"
NPROC="$(nproc)"

MOCAP_SRC="$CRAZYSWARM_WS/src/crazyswarm/externalDependencies/libmotioncapture"
NOKOV_SDK_LIB="$MOCAP_SRC/deps/nokov_sdk/lib/x64"
CRAZYFLIE_CPP_SO="$CRAZYSWARM_WS/devel/lib/libcrazyflie_cpp.so"
OBJECTTRACKER_SO="$CRAZYSWARM_WS/devel/lib/liblibobjecttracker.so"

for req in "$MOCAP_SRC/CMakeLists.txt" "$NOKOV_SDK_LIB/libnokov_sdk.so" \
           "$CRAZYFLIE_CPP_SO" "$OBJECTTRACKER_SO" "$ROS_DIR/lib/libroscpp.so"; do
  if [[ ! -e "$req" ]]; then
    echo "ERROR: Required dependency missing: $req" >&2
    exit 1
  fi
done

mkdir -p "$BUILD_DIR" "$MOCAP_BUILD_DIR"

echo "[1/4] Building Nokov-only liblibmotioncapture.so ..."
cmake \
  -S "$MOCAP_SRC" \
  -B "$MOCAP_BUILD_DIR" \
  -DCMAKE_BUILD_TYPE=Release \
  -DBUILD_SHARED_LIBS=ON \
  -DLIBMOTIONCAPTURE_BUILD_PYTHON_BINDINGS=OFF \
  -DLIBMOTIONCAPTURE_BUILD_EXAMPLE=OFF \
  -DLIBMOTIONCAPTURE_ENABLE_NOKOV=ON \
  -DLIBMOTIONCAPTURE_ENABLE_QUALISYS=OFF \
  -DLIBMOTIONCAPTURE_ENABLE_OPTITRACK=OFF \
  -DLIBMOTIONCAPTURE_ENABLE_OPTITRACK_CLOSED_SOURCE=OFF \
  -DLIBMOTIONCAPTURE_ENABLE_VICON=OFF \
  -DLIBMOTIONCAPTURE_ENABLE_VRPN=OFF \
  -DLIBMOTIONCAPTURE_ENABLE_FZMOTION=OFF \
  -DLIBMOTIONCAPTURE_ENABLE_MOTIONANALYSIS=OFF
cmake --build "$MOCAP_BUILD_DIR" -j"$NPROC"
cp -f "$MOCAP_BUILD_DIR/liblibmotioncapture.so" "$BUILD_DIR/liblibmotioncapture.so"

echo "[2/4] Building libctbr_entry_transport.so ..."
g++ -std=c++14 -O2 -fPIC -shared \
  -Wl,-soname,libctbr_entry_transport.so \
  -I"$SCRIPT_DIR/include/crazyflie_cpp" \
  -I"$SCRIPT_DIR/src" \
  "$SCRIPT_DIR/src/ctbr_entry_transport.cpp" \
  "$SCRIPT_DIR/src/background_transport.cpp" \
  "$SCRIPT_DIR/src/ctbr_entry_trace.cpp" \
  -L"$CRAZYSWARM_WS/devel/lib" \
  -lcrazyflie_cpp \
  -lusb-1.0 \
  -pthread \
  -Wl,-rpath,"$CRAZYSWARM_WS/devel/lib" \
  -o "$BUILD_DIR/libctbr_entry_transport.so"

echo "[3/4] Compiling and linking patched crazyswarm_server ..."
/usr/bin/c++ \
  -I"$SCRIPT_DIR/include" \
  -I"$SCRIPT_DIR/src" \
  -DBOOST_ALL_NO_LIB \
  -DDISABLE_LIBUSB_1_0 \
  -DDISABLE_PCAP \
  -DDISABLE_PNG \
  -DROSCONSOLE_BACKEND_LOG4CXX \
  -DROS_BUILD_SHARED_LIBS=1 \
  -DROS_PACKAGE_NAME=\"crazyswarm\" \
  -Dqh_QHpointer \
  -DvtkRenderingContext2D_AUTOINIT='1(vtkRenderingContextOpenGL2)' \
  -DvtkRenderingCore_AUTOINIT='3(vtkInteractionStyle,vtkRenderingFreeType,vtkRenderingOpenGL2)' \
  -I"$CRAZYSWARM_WS/devel/include" \
  -I"$CRAZYSWARM_WS/src/crazyflie_tools/crazyflie_cpp/include" \
  -I"$CRAZYSWARM_WS/src/externalDependencies/libobjecttracker/include" \
  -I"$ROS_DIR/include" \
  -I"$ROS_DIR/share/xmlrpcpp/cmake/../../../include/xmlrpcpp" \
  -I"$MOCAP_SRC/include" \
  -I"$CRAZYSWARM_WS/src/crazyswarm/../externalDependencies/libobjecttracker/include" \
  -I"$CRAZYSWARM_WS/src/crazyswarm/../../../crazyflie-firmware/src/modules/interface" \
  -isystem /usr/include/vtk-7.1 \
  -isystem /usr/include/freetype2 \
  -isystem /usr/include/eigen3 \
  -isystem /usr/include/pcl-1.10 \
  -isystem /usr/include/ni \
  -isystem /usr/include/openni2 \
  -O2 -g -DNDEBUG -pthread -std=gnu++14 \
  -c "$SCRIPT_DIR/src/crazyswarm_server.cpp" \
  -o "$BUILD_DIR/crazyswarm_server.cpp.o"

/usr/bin/c++ \
  -O2 -g -DNDEBUG -rdynamic \
  "$BUILD_DIR/crazyswarm_server.cpp.o" \
  -o "$BUILD_DIR/crazyswarm_server" \
  -L"$BUILD_DIR" \
  -L"$NOKOV_SDK_LIB" \
  -Wl,-rpath,'$ORIGIN':"$NOKOV_SDK_LIB":"$CRAZYSWARM_WS/devel/lib":"$ROS_DIR/lib" \
  -Wl,--enable-new-dtags \
  -lctbr_entry_transport \
  -llibmotioncapture \
  "$CRAZYFLIE_CPP_SO" \
  "$OBJECTTRACKER_SO" \
  "$ROS_DIR/lib/libtf_conversions.so" \
  "$ROS_DIR/lib/libkdl_conversions.so" \
  -lorocos-kdl \
  "$ROS_DIR/lib/libtf.so" \
  "$ROS_DIR/lib/libtf2_ros.so" \
  "$ROS_DIR/lib/libactionlib.so" \
  "$ROS_DIR/lib/libmessage_filters.so" \
  "$ROS_DIR/lib/libroscpp.so" \
  -lpthread \
  /usr/lib/x86_64-linux-gnu/libboost_chrono.so.1.71.0 \
  /usr/lib/x86_64-linux-gnu/libboost_filesystem.so.1.71.0 \
  "$ROS_DIR/lib/libxmlrpcpp.so" \
  "$ROS_DIR/lib/libtf2.so" \
  "$ROS_DIR/lib/librosconsole.so" \
  "$ROS_DIR/lib/librosconsole_log4cxx.so" \
  "$ROS_DIR/lib/librosconsole_backend_interface.so" \
  -llog4cxx \
  /usr/lib/x86_64-linux-gnu/libboost_regex.so.1.71.0 \
  "$ROS_DIR/lib/libroscpp_serialization.so" \
  "$ROS_DIR/lib/librostime.so" \
  /usr/lib/x86_64-linux-gnu/libboost_date_time.so.1.71.0 \
  "$ROS_DIR/lib/libcpp_common.so" \
  /usr/lib/x86_64-linux-gnu/libboost_system.so.1.71.0 \
  /usr/lib/x86_64-linux-gnu/libboost_thread.so.1.71.0 \
  /usr/lib/x86_64-linux-gnu/libconsole_bridge.so.0.4 \
  -lusb-1.0 \
  -lnokov_sdk \
  /usr/lib/x86_64-linux-gnu/libpcl_common.so \
  /usr/lib/x86_64-linux-gnu/libpcl_io.so \
  /usr/lib/x86_64-linux-gnu/libpcl_octree.so \
  /usr/lib/x86_64-linux-gnu/libpcl_kdtree.so \
  /usr/lib/x86_64-linux-gnu/libpcl_search.so \
  /usr/lib/x86_64-linux-gnu/libpcl_filters.so \
  /usr/lib/x86_64-linux-gnu/libboost_atomic.so.1.71.0 \
  -lboost_system -lboost_filesystem -lboost_date_time -lboost_iostreams -lboost_regex \
  -lm

echo "[4/4] Auditing ELF dependencies, rpath, and v23-v27 binary markers ..."
python3 - "$BUILD_DIR" <<'PY'
import hashlib
import subprocess
import sys
from pathlib import Path

build_dir = Path(sys.argv[1]).resolve()
server = build_dir / "crazyswarm_server"
addon = build_dir / "libctbr_entry_transport.so"
mocap = build_dir / "liblibmotioncapture.so"

for p in (server, addon, mocap):
    assert p.is_file(), f"missing build output: {p}"

dyn = subprocess.check_output(["readelf", "-d", str(server)], text=True)
assert "src/IPC" not in dyn, "stale src/IPC path found in readelf -d"
assert "NatNet" not in dyn and "natnet" not in dyn.lower(), "NatNet found in readelf -d"
assert "$ORIGIN" in dyn, "$ORIGIN missing from RUNPATH/RPATH"
assert "[libctbr_entry_transport.so]" in dyn, "NEEDED libctbr_entry_transport.so missing"
assert "[liblibmotioncapture.so]" in dyn, "NEEDED liblibmotioncapture.so missing"

ldd_out = subprocess.check_output(["ldd", str(server)], text=True)
assert "not found" not in ldd_out, f"unresolved shared library:\n{ldd_out}"
assert "natnet" not in ldd_out.lower(), f"NatNet loaded in ldd:\n{ldd_out}"
assert str(mocap) in ldd_out, f"liblibmotioncapture.so did not resolve to {mocap}:\n{ldd_out}"
assert str(addon) in ldd_out, f"libctbr_entry_transport.so did not resolve to {addon}:\n{ldd_out}"
assert "libnokov_sdk.so" in ldd_out, f"libnokov_sdk.so missing in ldd:\n{ldd_out}"

mocap_ldd = subprocess.check_output(["ldd", str(mocap)], text=True)
assert "natnet" not in mocap_ldd.lower(), f"NatNet linked into mocap lib:\n{mocap_ldd}"
assert "libnokov_sdk.so" in mocap_ldd, f"libnokov_sdk.so missing in mocap lib:\n{mocap_ldd}"

addon_blob = addon.read_bytes()
server_blob = server.read_bytes()

assert b'"capacity":65536' in addon_blob, "v27 trace capacity 65536 missing from addon"
assert b"MOCAP_QUARANTINE_RESYNC" in addon_blob, "v25 mocap resync marker missing from addon"
assert b"mocap_quarantined" not in addon_blob, "v25 early-return symbol still present in addon"

assert b"LATE_PACKET_FAILURE_TOLERATED" in server_blob, "v23 packet tolerance missing"
assert b"TRANSPORT_UNCERTAIN_OBSERVED" in server_blob, "v24 transport grace missing"
assert b"MOCAP_STALE_TOLERATED" in server_blob, "v26 mocap stale marker missing"
assert (300000000).to_bytes(4, "little") in server_blob, "v26 300ms mocap window missing"
assert (400000000).to_bytes(4, "little") in server_blob, "v26 400ms transport grace missing"
assert (15).to_bytes(4, "little") in server_blob, "v26 consecutive failure limit 15 missing"

def sha256(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()

print("CTBR runtime build & audit PASSED:")
print(f"  server : {server} ({sha256(server)[:12]})")
print(f"  addon  : {addon} ({sha256(addon)[:12]})")
print(f"  mocap  : {mocap} ({sha256(mocap)[:12]})")
PY
