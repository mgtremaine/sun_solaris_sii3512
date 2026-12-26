#!/bin/sh
#
# sii3512_bench.sh — Throughput benchmark for SiI3512 SATA on Solaris 9
#
# Usage: sii3512_bench.sh [raw-device] [mount-point]
#   raw-device  — raw disk slice for raw I/O tests (default: /dev/rdsk/c2d2s0)
#   mount-point — mounted filesystem for FS tests (default: /mnt)
#
# Runs dd-based sequential read/write tests, varies block sizes,
# checks data integrity, and captures iostat during each test.
#
# Expected results on Ultra 5/10 with polling driver: 5-20 MB/s
#

RAW_DEV="${1:-/dev/rdsk/c2d2s0}"
MNT="${2:-/mnt}"

# Derive the backup slice (s2 = whole disk) for safe raw writes
WRITE_DEV=$(echo "$RAW_DEV" | sed 's/s[0-9]*$/s2/')

LOGDIR="/tmp/sii3512_bench.$$"
mkdir -p "$LOGDIR"

SUMMARY="$LOGDIR/summary.txt"
IOSTAT_LOG=""

# ---- helpers --------------------------------------------------------

log() {
    echo "=== $* ==="
    echo "=== $* ===" >> "$SUMMARY"
}

# Start iostat in background, capturing to a per-test log file
start_iostat() {
    _tag="$1"
    IOSTAT_LOG="$LOGDIR/iostat_${_tag}.log"
    iostat -xn 1 > "$IOSTAT_LOG" 2>&1 &
    IOSTAT_PID=$!
}

stop_iostat() {
    if [ -n "$IOSTAT_PID" ]; then
        kill "$IOSTAT_PID" 2>/dev/null
        wait "$IOSTAT_PID" 2>/dev/null
        IOSTAT_PID=""
    fi
}

# Run a dd command, parse elapsed time and compute MB/s.
# Solaris dd prints "X+Y records out" and a timing line to stderr.
# We use /usr/bin/time to get wall-clock seconds.
run_dd() {
    _label="$1"
    shift
    _tmptime="$LOGDIR/dd_time.tmp"

    log "$_label"
    echo "  cmd: dd $*"
    echo "  cmd: dd $*" >> "$SUMMARY"

    # Use /usr/bin/time -p for POSIX portable output (real/user/sys)
    if [ -x /usr/bin/ptime ]; then
        TIMECMD="/usr/bin/ptime"
    else
        TIMECMD="/usr/bin/time"
    fi

    # Run dd, capture stderr (which has both dd stats and time output)
    $TIMECMD dd "$@" 2>"$_tmptime"
    _rc=$?

    if [ $_rc -ne 0 ]; then
        echo "  FAILED (rc=$_rc)"
        echo "  FAILED (rc=$_rc)" >> "$SUMMARY"
        cat "$_tmptime"
        return $_rc
    fi

    # Extract bytes transferred and elapsed time from dd stderr
    # Solaris dd stderr: "N+M records in\nN+M records out"
    # /usr/bin/time adds: "\nreal  Xm Y.YYs" or POSIX "real X.XX"
    cat "$_tmptime"

    # Try to parse the dd byte count line (Solaris dd doesn't print bytes,
    # so we compute from records and block size)
    _records=$(grep 'records out' "$_tmptime" | awk '{print $1}' | sed 's/+.*//')
    # Parse real time from /usr/bin/time output.
    # Solaris formats: "real       20.522" or "real     2:43.933"
    _real=$(grep 'real' "$_tmptime" | head -1 | awk '{print $NF}')
    # Handle M:SS.sss format (colon-separated minutes)
    case "$_real" in
        *:*)
            _min=$(echo "$_real" | sed 's/:.*//')
            _sec=$(echo "$_real" | sed 's/[^:]*://')
            _elapsed=$(echo "$_min $_sec" | awk '{printf "%.3f", $1*60 + $2}')
            ;;
        *m*)
            # Handle XmY.YYs format (e.g., 0m3.45s)
            _real=$(echo "$_real" | sed 's/s$//')
            _min=$(echo "$_real" | sed 's/m.*//')
            _sec=$(echo "$_real" | sed 's/.*m//')
            _elapsed=$(echo "$_min $_sec" | awk '{printf "%.3f", $1*60 + $2}')
            ;;
        *)
            _elapsed="$_real"
            ;;
    esac

    # Compute throughput if we have both values
    if [ -n "$_elapsed" ] && [ -n "$_records" ]; then
        # Extract bs= value from the dd arguments
        _bs=""
        for _arg in "$@"; do
            case "$_arg" in
                bs=*)  _bs=$(echo "$_arg" | sed 's/bs=//') ;;
            esac
        done
        # Convert bs shorthand to bytes
        case "$_bs" in
            *k) _bsval=$(echo "$_bs" | sed 's/k//' | awk '{print $1 * 1024}') ;;
            *m) _bsval=$(echo "$_bs" | sed 's/m//' | awk '{print $1 * 1048576}') ;;
            *)  _bsval="$_bs" ;;
        esac
        _bytes=$(echo "$_records $_bsval" | awk '{printf "%.0f", $1 * $2}')
        _mbps=$(echo "$_bytes $_elapsed" | awk '{if ($2 > 0) printf "%.2f", $1/1048576/$2; else print "N/A"}')
        _mb=$(echo "$_bytes" | awk '{printf "%.1f", $1/1048576}')
        echo "  => ${_mb} MB in ${_elapsed}s = ${_mbps} MB/s"
        echo "  => ${_mb} MB in ${_elapsed}s = ${_mbps} MB/s" >> "$SUMMARY"
    else
        echo "  => (could not parse timing)"
        echo "  => (could not parse timing)" >> "$SUMMARY"
    fi
    echo "" >> "$SUMMARY"
}

cleanup() {
    stop_iostat
    rm -f "$MNT/testfile" "$LOGDIR/pattern_write.dat" "$LOGDIR/pattern_read.dat" "$LOGDIR/dd_time.tmp"
}
trap cleanup EXIT INT TERM

# ---- preflight checks -----------------------------------------------

echo "SiI3512 Throughput Benchmark"
echo "  Raw device : $RAW_DEV"
echo "  Write dev  : $WRITE_DEV (s2 backup slice)"
echo "  Filesystem : $MNT"
echo "  Logs       : $LOGDIR"
echo ""

# Verify device exists
if [ ! -c "$RAW_DEV" ]; then
    echo "ERROR: $RAW_DEV does not exist or is not a character device"
    exit 1
fi

# Verify mount point
if ! df "$MNT" >/dev/null 2>&1; then
    echo "WARNING: $MNT does not appear to be mounted — skipping FS tests"
    SKIP_FS=1
fi

echo "Starting tests..."
echo "" > "$SUMMARY"
echo "SiI3512 Benchmark Results — $(date)" >> "$SUMMARY"
echo "Raw device: $RAW_DEV" >> "$SUMMARY"
echo "" >> "$SUMMARY"

# ---- Test 1: Raw sequential read (32 MB) ----------------------------

start_iostat "raw_read"
run_dd "Test 1: Raw sequential read (32 MB, bs=32k)" \
    if="$RAW_DEV" of=/dev/null bs=32k count=1024
stop_iostat

# ---- Test 2: Raw sequential write (32 MB to safe offset on s2) ------

start_iostat "raw_write"
run_dd "Test 2: Raw sequential write (32 MB, bs=32k)" \
    if=/dev/zero of="$WRITE_DEV" bs=32k count=1024 seek=200000
stop_iostat

# ---- Test 3: Filesystem write (64 MB) -------------------------------

if [ -z "$SKIP_FS" ]; then
    start_iostat "fs_write"
    run_dd "Test 3: Filesystem write (64 MB, bs=32k)" \
        if=/dev/zero of="$MNT/testfile" bs=32k count=2048
    stop_iostat

    # ---- Test 4: Filesystem read-back --------------------------------

    start_iostat "fs_read"
    run_dd "Test 4: Filesystem read-back (bs=32k)" \
        if="$MNT/testfile" of=/dev/null bs=32k
    stop_iostat

    rm -f "$MNT/testfile"
fi

# ---- Test 5: Block size variation (raw read) -------------------------

log "Test 5: Block size variation (raw sequential read)"
for _bs in 512 4k 8k 32k; do
    # Read ~4 MB worth of data at each block size
    case "$_bs" in
        512)  _cnt=8192 ;;
        4k)   _cnt=1024 ;;
        8k)   _cnt=512  ;;
        32k)  _cnt=128  ;;
    esac
    start_iostat "bs_${_bs}"
    run_dd "  bs=$_bs (4 MB)" if="$RAW_DEV" of=/dev/null bs="$_bs" count="$_cnt"
    stop_iostat
done

# ---- Test 6: Data integrity check ------------------------------------

log "Test 6: Data integrity check"

PATTERN_FILE="$LOGDIR/pattern_write.dat"
READBACK_FILE="$LOGDIR/pattern_read.dat"

# Generate a known pattern (256 KB of repeated bytes)
echo "  Generating 256 KB test pattern..."
dd if=/dev/urandom of="$PATTERN_FILE" bs=32k count=8 2>/dev/null

if [ -z "$SKIP_FS" ]; then
    # Write pattern to filesystem
    echo "  Writing pattern to $MNT/integrity_test..."
    dd if="$PATTERN_FILE" of="$MNT/integrity_test" bs=32k 2>/dev/null

    # Sync to ensure data hits disk
    sync
    sleep 1

    # Read back
    echo "  Reading back..."
    dd if="$MNT/integrity_test" of="$READBACK_FILE" bs=32k 2>/dev/null

    # Compare
    if cmp -s "$PATTERN_FILE" "$READBACK_FILE"; then
        echo "  PASS: Data integrity verified (256 KB)"
        echo "  Test 6: PASS — data integrity verified (256 KB)" >> "$SUMMARY"
    else
        echo "  FAIL: Data mismatch detected!"
        echo "  Test 6: FAIL — data mismatch!" >> "$SUMMARY"
        cmp "$PATTERN_FILE" "$READBACK_FILE"
    fi
    rm -f "$MNT/integrity_test"
else
    echo "  Skipped (no filesystem mounted)"
    echo "  Test 6: Skipped (no filesystem)" >> "$SUMMARY"
fi

rm -f "$PATTERN_FILE" "$READBACK_FILE"

# ---- Summary ---------------------------------------------------------

echo ""
echo "========================================"
echo "         BENCHMARK SUMMARY"
echo "========================================"
cat "$SUMMARY"
echo "========================================"
echo ""
echo "iostat logs saved in: $LOGDIR/"
echo "Full summary: $SUMMARY"
