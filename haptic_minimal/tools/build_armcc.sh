#!/usr/bin/env bash
# Command-line build of the Keil MDK project without launching uVision.
#
# Mirrors MDK-ARM/haptic_minimal.uvprojx: ARMCC V5 (AC5), --cpu Cortex-M4.fp,
# -O1 (Keil Optim=2), --c99, standard C library (useUlib=0),
# USE_HAL_DRIVER + STM32F405xx, same include paths, same scatter regions.
#
#   bash tools/build_armcc.sh            # incremental build + size summary
#   bash tools/build_armcc.sh --clean    # wipe the output directory first
#   BUILD_OUT=/path bash tools/build_armcc.sh
#
# The output directory defaults to a temporary directory because the agent's
# sandboxed shell cannot write inside the workspace; MDK-ARM/build/ holds the
# uVision artifacts that actually get flashed and is never touched here.
#
# Exit code is 0 only when every translation unit compiles, the link succeeds
# and the HEX image is produced.

set -u

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
# armcc is a native Windows binary: include/source arguments must be Windows
# paths, because MSYS does not rewrite a "-I/posix/path" argument.
if command -v cygpath >/dev/null 2>&1; then
    ROOT_WIN="$(cygpath -m "$ROOT")"
else
    ROOT_WIN="$ROOT"
fi
OUT="${BUILD_OUT:-${TMPDIR:-/tmp}/haptic_build_cli}"
KEIL="${KEIL_ROOT:-D:/Keil_v5}"
ARMCC="$KEIL/ARM/ARMCC/Bin/armcc"
ARMASM="$KEIL/ARM/ARMCC/Bin/armasm"
ARMLINK="$KEIL/ARM/ARMCC/Bin/armlink"
FROMELF="$KEIL/ARM/ARMCC/Bin/fromelf"

if [ "${1:-}" = "--clean" ]; then
    rm -rf "$OUT"
fi
mkdir -p "$OUT" || exit 2

for tool in "$ARMCC" "$ARMASM" "$ARMLINK" "$FROMELF"; do
    if [ ! -x "$tool" ]; then
        echo "error: missing toolchain executable: $tool" >&2
        exit 2
    fi
done

CPU="Cortex-M4.fp"
CFLAGS=(--cpu "$CPU" -c --c99 -O1 -g --split_sections)
DEFS=(-DUSE_HAL_DRIVER -DSTM32F405xx)
INCS=(
    -I"$ROOT_WIN/Core/Inc"
    -I"$ROOT_WIN/Drivers/STM32F4xx_HAL_Driver/Inc"
    -I"$ROOT_WIN/Drivers/STM32F4xx_HAL_Driver/Inc/Legacy"
    -I"$ROOT_WIN/Drivers/CMSIS/Device/ST/STM32F4xx/Include"
    -I"$ROOT_WIN/Drivers/CMSIS/Include"
    -I"$ROOT_WIN/Myproject"
)

# Source list mirrors the target's groups in the .uvprojx, in link order.
CSRC="
Core/Src/main.c
Core/Src/stm32f4xx_it.c
Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_adc.c
Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_adc_ex.c
Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_rcc.c
Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_rcc_ex.c
Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_flash.c
Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_flash_ex.c
Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_gpio.c
Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_dma.c
Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_pwr.c
Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_pwr_ex.c
Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_cortex.c
Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal.c
Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_spi.c
Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_tim.c
Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_tim_ex.c
Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_uart.c
Core/Src/system_stm32f4xx.c
Myproject/angle.c
Myproject/torque.c
Myproject/pwm_control.c
Myproject/closed_loop.c
Myproject/controller.c
Myproject/link.c
"

fail=0
objs=()

# Rebuild an object only when its source or any project header is newer.
newest_header=$(ls -t "$ROOT"/Myproject/*.h "$ROOT"/Core/Inc/*.h 2>/dev/null | head -1)

for src in $CSRC; do
    name=$(basename "$src" .c)
    obj="$OUT/$name.o"
    if [ ! -f "$obj" ] || [ "$ROOT/$src" -nt "$obj" ] ||
       { [ -n "$newest_header" ] && [ "$newest_header" -nt "$obj" ]; }; then
        if ! "$ARMCC" "${CFLAGS[@]}" "${DEFS[@]}" "${INCS[@]}" -o "$obj" "$ROOT_WIN/$src"; then
            echo "FAILED: $src" >&2
            fail=1
            continue
        fi
    fi
    objs+=("$obj")
done

startup_obj="$OUT/startup_stm32f405xx.o"
if [ ! -f "$startup_obj" ] || [ "$ROOT/MDK-ARM/startup_stm32f405xx.s" -nt "$startup_obj" ]; then
    if ! "$ARMASM" --cpu "$CPU" -g \
        -o "$startup_obj" "$ROOT_WIN/MDK-ARM/startup_stm32f405xx.s"; then
        echo "FAILED: startup_stm32f405xx.s" >&2
        fail=1
    fi
fi
objs=("$startup_obj" "${objs[@]}")

if [ "$fail" -ne 0 ]; then
    echo "build: compilation failed" >&2
    exit 1
fi

# Same scatter regions as the uVision-generated file (1 MiB flash, 112K + 16K RAM).
cat > "$OUT/haptic_minimal.sct" <<'SCT'
LR_IROM1 0x08000000 0x00100000  {
  ER_IROM1 0x08000000 0x00100000  {
   *.o (RESET, +First)
   *(InRoot$$Sections)
   .ANY (+RO)
   .ANY (+XO)
  }
  RW_IRAM1 0x20000000 0x0001C000  {
   .ANY (+RW +ZI)
  }
  RW_IRAM2 0x2001C000 0x00004000  {
   .ANY (+RW +ZI)
  }
}
SCT

if ! "$ARMLINK" --cpu "$CPU" --strict --remove --scatter "$OUT/haptic_minimal.sct" \
    --summary_stderr --info sizes --info totals --info unused \
    --map --list "$OUT/haptic_minimal.map" \
    -o "$OUT/haptic_minimal.axf" "${objs[@]}"; then
    echo "build: link failed" >&2
    exit 1
fi

if ! "$FROMELF" --i32combined --output "$OUT/haptic_minimal.hex" "$OUT/haptic_minimal.axf"; then
    echo "build: fromelf failed" >&2
    exit 1
fi

echo
echo "build: OK -> $OUT/haptic_minimal.axf"
echo "build:      $OUT/haptic_minimal.hex ($(wc -c < "$OUT/haptic_minimal.hex") bytes)"
