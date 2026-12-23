#!/bin/sh
# Boot the RTEMS IOC with simulated boards in QEMU, with /epics on NFS as on the
# board:  boot.sh <directory with ioc.boot, runtime/, dbd/>. Ctrl-C stops it.
# CA on localhost:$CA_PORT (EPICS_CA_NAME_SERVERS). Console in <directory>/console.log
set -e
here=$(cd "$(dirname "$0")" && pwd)
dir=$(cd "$1" && pwd)
export=$dir/export
mkdir -p "$export/ioc" "$export/calib"
cp -R "$dir/runtime" "$export/"
cp -R "$dir/dbd" "$export/ioc/"
trap 'kill $nfsd $qemu 2>/dev/null' EXIT INT TERM
if [ -z "$NFS_PATH" ]; then     # else: served as $NFS_PATH by a server already running
    python3 "$here/nfsd2.py" "$export" > "$dir/nfsd.log" 2>&1 & nfsd=$!
    sleep 1
    kill -0 $nfsd || { cat "$dir/nfsd.log"; exit 1; }
fi
cd "$dir"                       # the BSP keeps 255 characters, file name included
rm -f console.log
qemu-system-i386 -m 512 -no-reboot -display none -serial file:console.log \
    -device i82559er,netdev=n0 \
    -netdev user,id=n0,hostfwd=tcp:127.0.0.1:${CA_PORT:-15064}-:5064 \
    -kernel ioc.boot -append "--video=off --console=/dev/com1 --novme IPADDR0=10.0.2.15 NETMASK=255.255.255.0 SERVER=10.0.2.2 NFSMOUNT=10.0.2.2:${NFS_PATH:-/}:/epics CMDLINE=/epics/runtime/st.cmd HOSTNAME=dante064" & qemu=$!
wait $qemu
