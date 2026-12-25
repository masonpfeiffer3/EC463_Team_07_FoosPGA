#!/bin/bash
# goalie.sh -- run the FoosPGA goalie (camera -> FPGA strategy -> motor) with
# limit-switch homing: creeps to the home switch, then the far limit switch,
# then parks at the exact middle, which becomes the centre (no hand positioning).
#
#   sudo ./goalie.sh             play, starts HELD, 1000 mm/s, 20000 mm/s^2
#   sudo ./goalie.sh fast        play, starts HELD, 1500 mm/s, 40000 mm/s^2
#   sudo ./goalie.sh cal         camera <-> motor calibration (after moving the camera)
#   sudo ./goalie.sh status      one status line, no motion
#   Extra options go straight to goalie_auto.py, e.g. --dir-invert
#
# Each session, after a boot:
#   1. sudo ./start_cam.sh                  (loads cam_track, sets AFI_FS)
#   2. sudo ./run_demo.sh                   (camera + HUD, in its own SSH window)
#   3. sudo ./goalie.sh                     (this: checks, link, then asks for 48 V)
# While running: a = arm, h = hold at goal centre, c = clear faults, q = quit (servo off)

set -e
cd "$(dirname "$0")"

K=25            # pulses per mm (2000 pulses/rev, 80 mm/rev), measured 2026-12-07
CENTER_OFFSET=0 # goal centre, mm from the middle of the two switches (+ = toward the limit
                # switch). 0 = the middle is the centre. Re-run "goalie.sh cal" after changing it.
COMMON="--usteps-per-mm $K --home span --center-offset-mm $CENTER_OFFSET --limits"
# old way (home switch only, 115 mm from the goal centre):
# COMMON="--usteps-per-mm $K --home switch --home-mm -115 --limits"

[ "$(id -u)" -eq 0 ] || { echo "run with sudo"; exit 1; }

# --- never touch the goalie's registers unless cam_track is loaded with 128-bit ports ---
active=$(xmutil listapps 2>/dev/null | awk '$1 == "cam_track" {v=$NF; gsub(",", "", v); print v}')
if [ "$active" != "0" ]; then
    echo "cam_track is not loaded: run  sudo ./start_cam.sh  first"; exit 1
fi
afi=$(python3 -c "import mmap,os;fd=os.open('/dev/mem',os.O_RDONLY|os.O_SYNC);m=mmap.mmap(fd,4096,mmap.MAP_SHARED,mmap.PROT_READ,offset=0xFD615000);print(hex(int.from_bytes(m[0:4],'little')&0xF00))")
if [ "$afi" != "0xa00" ]; then
    echo "AFI_FS = $afi (want 0xa00): run  sudo ./start_cam.sh  (never a bare xmutil loadapp)"; exit 1
fi

mode=play                                   # no mode word (or only options) = play
case "${1:-}" in play|fast|cal|status) mode=$1; shift ;; esac
case "$mode" in
    status)
        exec python3 goalie_auto.py status "$@" ;;
    cal)
        python3 goalie_bringup.py link
        read -p "Switch 48 V on, check the E-stop is released, then Enter... "
        exec python3 goalie_auto.py cal $COMMON "$@" ;;
    play|fast)
        if [ "$mode" = fast ]; then SPEED="--max-speed-mm-s 1500 --accel-mm-s2 40000"
        else SPEED="--max-speed-mm-s 1000 --accel-mm-s2 20000"; fi
        python3 goalie_bringup.py link
        read -p "Switch 48 V on, check the E-stop is released, then Enter... "
        exec python3 goalie_auto.py run $COMMON $SPEED --held "$@" ;;
    *)
        echo "usage: sudo ./goalie.sh [play|fast|cal|status] [extra goalie_auto.py options]"; exit 1 ;;
esac
