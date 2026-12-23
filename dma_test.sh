#!/bin/sh
# PRBS generator -> mSGDMA -> F2H bridge (CCU) -> HPS DDR, one fixed-length transfer.
# Works with plain sh. Run as root:
#   sh f2h_dma_test_v3.sh            standard descriptors (slave span 0x10)
#   EXT=1 sh f2h_dma_test_v3.sh      extended descriptors (slave span 0x20)
#   STAGE=1 sh f2h_dma_test_v3.sh    register reads only (no writes, no DMA)
#   STAGE=2 sh f2h_dma_test_v3.sh    also buffer write/read-back (no DMA)
# Every access is printed BEFORE it happens, so after a crash the last line
# printed is the access that caused it.
# Register writes use wd2 (write-only access). Reads, and writes to the DDR
# buffer, use devmem2. Never use devmem2 on GEN+0x20 or the descriptor slave:
# it reads before writing, and reading those crashes the board.

GEN=0x2004020000      # PRBS pattern generator CSR
CSR=0x2004021000      # mSGDMA CSR
DESC=0x2004022000     # mSGDMA descriptor slave
H2F=0x2000000000      # base of the HPS-to-FPGA window; wd2 takes offsets from here
WD2_DEV=${WD2_DEV:-rfpe0.axi.user.0}
BUF=0x40000000        # reserved DDR buffer
LEN=${LEN:-2048}      # bytes; LEN + 4 must fit inside the reservation
BEAT=${BEAT:-16}      # stream width in bytes (128-bit = 16)
EXT=${EXT:-0}
STAGE=${STAGE:-3}
IOMEM=${IOMEM:-/proc/iomem}
MARK=0xDEADBEEF

for t in wd2 devmem2; do
    command -v $t >/dev/null 2>&1 || { echo "$t not found"; exit 1; }
done

pause() { sleep 0.1 2>/dev/null || sleep 1; }     # let the console print first
hex()   { printf '0x%x' "$(($1))"; }

wr() {  # register address, value, label  (wd2, no read)
    a=$(printf '0x%08x' $(($1 - H2F))); v=$(hex "$2")
    echo "  wd2 write $a = $v   $3"; pause
    wd2 write "$WD2_DEV" "$a" "$v" || { echo "write failed"; exit 1; }
}
wrmem() {  # DDR address, value, label  (devmem2)
    a=$(hex "$1"); v=$(hex "$2")
    echo "  write $a = $v   $3"; pause
    devmem2 "$a" w "$v" >/dev/null || { echo "write failed"; exit 1; }
}
rd() {  # address, label ; result in $R
    a=$(hex "$1")
    echo "  read  $a   $2"; pause
    R=$(devmem2 "$a" w | sed -n 's/.*at address.*: *\(0x[0-9A-Fa-f]*\).*/\1/p' | tail -n 1)
    [ -n "$R" ] || { echo "read failed"; exit 1; }
    echo "        -> $R"
}

if ! grep -qi '^40000000-[0-9a-f]* : reserved' "$IOMEM"; then
    echo "STOP: 0x40000000 is not a reserved region in $IOMEM."
    echo "The DMA would overwrite memory Linux is using. Fix the device tree first."
    exit 1
fi
# The whole test, including the marker past the end, must stay in the reservation
end=$(grep -i '^40000000-' "$IOMEM" | head -n 1); end=${end#*-}; end=${end%% *}
size=$((0x$end + 1 - BUF))
echo "Reserved buffer: $size bytes.  Transfer: $LEN bytes."
if [ $((LEN + 4)) -gt $size ]; then
    echo "STOP: LEN + 4 bytes does not fit in the reservation."; exit 1
fi
if [ "$LEN" -lt 16 ] || [ "$BEAT" -lt 1 ] ||
   [ $((LEN % 16)) -ne 0 ] || [ $((LEN % BEAT)) -ne 0 ]; then
    echo "LEN (decimal bytes) must be a multiple of 16 and of BEAT"; exit 1
fi

echo "== Stage 1: read registers"
rd $((CSR + 0x0))  "mSGDMA status"
rd $((CSR + 0x4))  "mSGDMA control"
rd $((GEN + 0x0))  "generator length"
rd $((GEN + 0x8))  "generator control"
rd $((GEN + 0xC))  "generator status"
rd $((GEN + 0x10)) "polynomial 31:0";   p=$((R))
rd $((GEN + 0x14)) "polynomial 63:32";  p=$((p | R))
rd $((GEN + 0x18)) "polynomial 95:64";  p=$((p | R))
rd $((GEN + 0x1C)) "polynomial 127:96"; p=$((p | R))
[ "$p" -ne 0 ] || echo "WARNING: polynomial is all zero; data may not be random"
[ "$STAGE" -ge 2 ] || { echo "Stage 1 OK"; exit 0; }

echo "== Stage 2: CPU access to the buffer"
wrmem $((BUF)) $MARK           "marker, first word"
wrmem $((BUF + LEN - 4)) $MARK "marker, last word"
wrmem $((BUF + LEN)) $MARK     "marker, just past the end"
rd $((BUF)) "read marker back"
[ $((R)) -eq $((MARK)) ] || { echo "Buffer read-back is wrong"; exit 1; }
[ "$STAGE" -ge 3 ] || { echo "Stage 2 OK"; exit 0; }

echo "== Stage 3: DMA"
wr $((GEN + 0x20)) 0x2 "generator stop"
wr $((GEN + 0x20)) 0x0 "generator stop release"
wr $((GEN + 0x0C)) 0xC "generator clear flags"
wr $((CSR + 0x4))  0x2 "mSGDMA reset"
n=0
while :; do
    rd $((CSR)) "mSGDMA status (bit 6 = resetting)"
    [ $((R & 0x40)) -ne 0 ] || break
    n=$((n + 1)); [ $n -lt 10 ] || { echo "mSGDMA stuck in reset"; exit 1; }
done
wr $((CSR)) 0x3FF             "mSGDMA clear status"
wr $((CSR + 0x4)) 0x0         "mSGDMA control"
wr $((GEN + 0x00)) $((LEN / BEAT)) "generator length in beats"
wr $((GEN + 0x04)) 0x0        "generator length, upper half"
wr $((GEN + 0x08)) 0x10       "generator control: fixed length, reload seed"
wr $((DESC + 0x0)) 0x0        "descriptor read address"
wr $((DESC + 0x4)) $((BUF))   "descriptor write address"
wr $((DESC + 0x8)) $((LEN))   "descriptor length in bytes"
if [ "$EXT" = 1 ]; then
    wr $((DESC + 0x0C)) 0x0        "descriptor burst/sequence"
    wr $((DESC + 0x10)) 0x00010000 "descriptor stride"
    wr $((DESC + 0x14)) 0x0        "descriptor read address high"
    wr $((DESC + 0x18)) 0x0        "descriptor write address high"
    wr $((DESC + 0x1C)) 0x80000000 "descriptor GO"
else
    wr $((DESC + 0x0C)) 0x80000000 "descriptor GO"
fi
rd $((CSR)) "mSGDMA status after GO"
wr $((GEN + 0x20)) 0x1 "generator START"
n=0
while :; do
    rd $((CSR)) "mSGDMA status (bit 0 = busy)"; s=$((R))
    [ $((s & 1)) -ne 0 ] || break
    n=$((n + 1)); [ $n -lt 10 ] || break
done
rd $((GEN + 0x0C)) "generator status";    g=$((R))
rd $((BUF)) "first word";                 first=$((R))
rd $((BUF + LEN - 4)) "last word";        last=$((R))
rd $((BUF + LEN)) "just past the end";    past=$((R))

echo "== Summary"
echo "DMA busy=$((s & 1))  generator running=$((g & 1)) complete=$(((g >> 1) & 1)) illegal_write=$(((g >> 3) & 1))"
M=$((MARK))
if   [ $((s & 1)) -ne 0 ];                         then echo "RESULT: DMA still busy"; exit 1
elif [ $first -eq $M ] || [ $last -eq $M ];        then echo "RESULT: DMA finished, but data is not in the buffer"; exit 1
elif [ $past -ne $M ];                             then echo "RESULT: data landed, but overran the end"; exit 1
else echo "RESULT: PASS"; fi