#!/bin/bash
# PRBS generator -> mSGDMA -> F2H bridge -> HPS DDR, one fixed-length transfer.
# Run as root:   ./f2h_dma_test.sh        (standard descriptors, slave span 0x10)
#                EXT=1 ./f2h_dma_test.sh  (extended descriptors, slave span 0x20)

GEN=0x2004020000      # PRBS pattern generator CSR
CSR=0x2004021000      # mSGDMA CSR
DESC=0x2004022000     # mSGDMA descriptor slave
BUF=0x40000000        # reserved DDR buffer (below 4 GB)
LEN=${LEN:-4096}      # bytes; must be a multiple of the stream width in bytes
EXT=${EXT:-0}
IOMEM=${IOMEM:-/proc/iomem}
MARK=0xDEADBEEF

wr() { devmem2 "$(printf '0x%x' $(($1)))" w "$(printf '0x%x' $(($2)))" >/dev/null \
         || { echo "write to $1 failed"; exit 1; }; }
rd() { devmem2 "$(printf '0x%x' $(($1)))" w | grep -i 'at address' | tail -n1 | awk '{print $NF}'; }

# --- Safety: refuse to run unless Linux has given up the buffer ---
if ! grep -qi '^40000000-[0-9a-f]* : reserved' "$IOMEM"; then
    echo "STOP: 0x40000000 is not a reserved region in $IOMEM."
    echo "The DMA would overwrite memory Linux is using. Fix the device tree first."
    exit 1
fi
if (( LEN < 16 || LEN % 16 || LEN > 0x0FFFFFF0 )); then
    echo "LEN must be a multiple of 16 and smaller than the 256 MB buffer"; exit 1
fi

# --- Markers: first word, last word, and one word past the end ---
wr $BUF $MARK
wr $((BUF + LEN - 4)) $MARK
wr $((BUF + LEN)) $MARK

# --- Stop the generator, then reset the DMA ---
wr $((GEN + 0x8)) 0x0
wr $((CSR + 0x4)) 0x2
for i in $(seq 100); do
    s=$(rd $CSR)
    (( s & 0x40 )) || break
    sleep 0.01
done
(( s & 0x40 )) && { echo "mSGDMA stuck in reset (status $s)"; exit 1; }
wr $CSR 0x3FF
wr $((CSR + 0x4)) 0x0
echo "mSGDMA status after reset: $(rd $CSR)"

# --- Queue the descriptor; the control word (Go) must be written last ---
wr $((DESC + 0x0)) 0x0
wr $((DESC + 0x4)) $BUF
wr $((DESC + 0x8)) $LEN
if (( EXT )); then
    wr $((DESC + 0x0C)) 0x0
    wr $((DESC + 0x10)) 0x00010000
    wr $((DESC + 0x14)) 0x0
    wr $((DESC + 0x18)) 0x0
    wr $((DESC + 0x1C)) 0x80000000
else
    wr $((DESC + 0x0C)) 0x80000000
fi
echo "mSGDMA status after Go:    $(rd $CSR)"

# --- Start the generator: length in bytes, then the run bit (24) ---
wr $((GEN + 0x0)) $LEN
wr $((GEN + 0x8)) 0x01000000

for i in $(seq 100); do
    s=$(rd $CSR)
    (( s & 1 )) || break
    sleep 0.01
done
g=$(rd $((GEN + 0x8)))

# --- Report ---
first=$(rd $BUF); last=$(rd $((BUF + LEN - 4))); past=$(rd $((BUF + LEN)))
echo "mSGDMA status:   $s  (busy=$(( s & 1 )))"
echo "Generator ctrl:  $g  (running=$(( (g >> 24) & 1 )))"
echo "First word:      $first"
echo "Last word:       $last"
echo "Word past end:   $past  (should still be $MARK)"

if   (( s & 1 ));                                 then echo "RESULT: DMA still busy"; exit 1
elif (( first == MARK || last == MARK ));         then echo "RESULT: DMA finished, but data is not in the buffer"; exit 1
elif (( past != MARK ));                          then echo "RESULT: data landed, but overran the end"; exit 1
else               