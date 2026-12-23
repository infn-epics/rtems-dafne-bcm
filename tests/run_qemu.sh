#!/bin/sh
# Build the image and test the RTEMS IOC in QEMU, three IOCs at the same time:
#   sim      complete, the gain lines are driven
#   missing  no ADC and no gain lines board
#   readonly gain lines only read
# Needs docker, qemu-system-i386, python3, caget/caput
cd "$(dirname "$0")/.."
export NTP_PORT=${NTP_PORT:-15123}
image=${IMAGE:-rtems-dafne-bcm:test}
[ -n "$NO_BUILD" ] || docker build --platform linux/amd64 -t "$image" . || exit 1

one() {     # name, CA port
    d=build/qemu/$1
    rm -rf "$d"; mkdir -p "$d/export/calib"
    cp tests/data/WCM* "$d/export/calib/"
    python3 - "$1" > "$d/ioc.yaml" <<'P'
import os, sys
extra = {"missing": '    adc_address: "0"\n    lines_address: "0"\n', "readonly": "    drive_lines: false\n"}
print(open("ibek/ioc-sim.yaml").read().replace(":15123", ":" + os.environ["NTP_PORT"]).replace("    mode: SIM\n", "    mode: SIM\n" + extra.get(sys.argv[1], "")), end="")
P
    # the generic IOC start.sh up to the launch: startup script and database
    docker run --rm --platform linux/amd64 -v "$PWD/$d:/out" \
        -v "$PWD/$d/ioc.yaml:/epics/ioc/config/ioc.yaml:ro" --entrypoint bash "$image" -c \
        'sed "/^# Launch the IOC/,\$d" /epics/ioc/start.sh > /tmp/gen.sh && bash /tmp/gen.sh > /out/ibek.log 2>&1 &&
         cp -rL /epics/runtime /epics/ioc/dbd /epics/ioc/bin/RTEMS-pc686/ioc.boot /out/' ||
        { echo "$1: runtime generation FAILED"; tail -20 "$d/ibek.log"; return 1; }
    printf 'NtpClockReport\nepicsThreadSleep 3\nBcmTrace BCM 500\n' >> "$d/runtime/st.cmd"
    CA_PORT=$2 NFS_PATH=/$1/export tests/qemu/boot.sh "$d" > "$d/boot.log" 2>&1 & boot=$!
    n=0
    while [ $n -lt 60 ] && ! grep -qs "BCM: ADCs" "$d/console.log"; do sleep 1; n=$((n+1)); done
    CA_PORT=$2 python3 tests/qemu/check.py "$d" "$1"; r=$?
    kill $boot; wait $boot 2>/dev/null
    return $r
}

mkdir -p build/qemu; rm -f build/qemu/ntp.off
# time servers for the IOCs, wrong on purpose: see ntpd.py
python3 tests/qemu/ntpd.py $NTP_PORT build/qemu/ntp.off > build/qemu/ntpd.log 2>&1 & ntpd=$!
python3 tests/qemu/nfsd2.py build/qemu > build/qemu/nfsd.log 2>&1 & nfsd=$!
trap 'kill $nfsd $ntpd 2>/dev/null' EXIT INT TERM
sleep 1
kill -0 $nfsd || { cat build/qemu/nfsd.log; exit 1; }
pids=; port=${CA_PORT:-15064}
for t in sim missing readonly; do
    one $t $port > "build/qemu/$t.txt" 2>&1 & pids="$pids $!"
    port=$((port+1))
done
result=0
for p in $pids; do wait $p || result=1; done
for t in sim missing readonly; do echo "== $t"; cat "build/qemu/$t.txt"; done
[ $result = 0 ] && echo "all passed" || echo FAILED
exit $result
