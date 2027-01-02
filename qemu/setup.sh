#!/bin/bash
#
# Set up QEMU build tree with HiSilicon CV300/EV300 SoC emulation.
# Run from the repository root:
#
#   bash qemu/setup.sh
#
# This will:
#   1. Clone QEMU 10.2.0 into qemu-src/
#   2. Copy all HiSilicon source files
#   3. Patch Kconfig and meson.build
#   4. Configure and build (arm target only)
#
set -e

QEMU_VERSION="v10.2.0"
QEMU_DIR="qemu-src"
SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
REPO_ROOT="$(dirname "$SCRIPT_DIR")"

cd "$REPO_ROOT"

# ── 1. Clone QEMU ──────────────────────────────────────────────────────
if [ -d "$QEMU_DIR" ]; then
    echo "qemu-src/ already exists, skipping clone"
else
    echo "Cloning QEMU $QEMU_VERSION..."
    git clone --depth 1 --branch "$QEMU_VERSION" \
        https://gitlab.com/qemu-project/qemu.git "$QEMU_DIR"
fi

# ── 2. Copy source files ───────────────────────────────────────────────
echo "Copying HiSilicon SoC sources..."

cp qemu/hw/arm/hisilicon.c          "$QEMU_DIR/hw/arm/"
cp qemu/hw/arm/hisilicon-dv500.c.inc "$QEMU_DIR/hw/arm/"
cp qemu/hw/arm/hisilicon-hi3520v100.c "$QEMU_DIR/hw/arm/"
cp qemu/include/hw/arm/hisilicon.h  "$QEMU_DIR/include/hw/arm/"
cp qemu/hw/arm/xiongmai.c           "$QEMU_DIR/hw/arm/"
cp qemu/include/hw/arm/xiongmai.h   "$QEMU_DIR/include/hw/arm/"
cp qemu/include/hw/misc/xm-ptz-head.h "$QEMU_DIR/include/hw/misc/"
cp qemu/include/hw/misc/xm-regtrace.h "$QEMU_DIR/include/hw/misc/"
cp qemu/include/hw/block/spinand-onfi.h "$QEMU_DIR/include/hw/block/"
cp qemu/hw/misc/xm-sfc.c            "$QEMU_DIR/hw/misc/"
cp qemu/hw/misc/xm-sysctl.c         "$QEMU_DIR/hw/misc/"
cp qemu/hw/misc/xm-ddrc.c           "$QEMU_DIR/hw/misc/"
cp qemu/hw/misc/xm-umctl2.c         "$QEMU_DIR/hw/misc/"
cp qemu/hw/misc/xm-isp2.c           "$QEMU_DIR/hw/misc/"
cp qemu/hw/misc/xm-vimu.c qemu/hw/misc/xm-pattern.c.inc qemu/hw/misc/xm-vta.c \
   qemu/hw/misc/xm-dmac.c \
                                    "$QEMU_DIR/hw/misc/"
cp qemu/hw/misc/xm-osd.c            "$QEMU_DIR/hw/misc/"
cp qemu/hw/misc/xm-nn.c             "$QEMU_DIR/hw/misc/"
cp qemu/hw/misc/xm-ptz-head.c       "$QEMU_DIR/hw/misc/"
cp qemu/hw/misc/xm-fft.c            "$QEMU_DIR/hw/misc/"
cp qemu/hw/misc/xm-vo.c             "$QEMU_DIR/hw/misc/"
cp qemu/hw/misc/xm-jpeg.c qemu/hw/misc/jpeg-enc.c qemu/hw/misc/jpeg-enc.h \
                                    "$QEMU_DIR/hw/misc/"
cp qemu/hw/misc/xm-audio.c          "$QEMU_DIR/hw/misc/"
cp qemu/hw/usb/atbm-wifi.c          "$QEMU_DIR/hw/usb/"
cp qemu/hw/usb/mt7601u-wifi.c       "$QEMU_DIR/hw/usb/"
cp qemu/hw/usb/rtl8733bu-wifi.c     "$QEMU_DIR/hw/usb/"
cp qemu/hw/usb/nvt-aic8800-wifi.c    "$QEMU_DIR/hw/usb/"
cp qemu/hw/misc/xm-hevc.c qemu/hw/misc/hevc-enc.c qemu/hw/misc/hevc-enc.h \
   qemu/hw/misc/hevc-enc-inter.c.inc \
                                    "$QEMU_DIR/hw/misc/"
cp qemu/hw/misc/xm-h1.c             "$QEMU_DIR/hw/misc/"
cp qemu/hw/misc/hantro-h264.c qemu/hw/misc/hantro-h264.h qemu/hw/misc/hantro-h264-tables.h \
   qemu/hw/misc/hantro-h264-inter.c.inc qemu/hw/misc/ref-row-view.h \
                                    "$QEMU_DIR/hw/misc/"
cp qemu/hw/misc/hevc-enc.c qemu/hw/misc/hevc-enc.h qemu/hw/misc/hevc-enc-inter.c.inc \
                                    "$QEMU_DIR/hw/misc/"
cp qemu/hw/misc/jpeg-enc.c qemu/hw/misc/jpeg-enc.h "$QEMU_DIR/hw/misc/"
# the baseline JPEG decoder behind rk-vdpu2
cp qemu/hw/misc/jpeg-dec.c qemu/hw/misc/jpeg-dec.h "$QEMU_DIR/hw/misc/"
cp qemu/hw/misc/xm-vi.c             "$QEMU_DIR/hw/misc/"
cp qemu/hw/i2c/xm-i2c.c             "$QEMU_DIR/hw/i2c/"
cp qemu/hw/i2c/xm-sensor.c          "$QEMU_DIR/hw/i2c/"
cp qemu/hw/gpio/xm-gpio.c           "$QEMU_DIR/hw/gpio/"
# The DVRs and NVRs (XM8520D, XM8521DV200, XM8536E): display, decoder,
# capture, scaler, OSD, H2 encoder, RTC, AHD receivers
cp qemu/hw/misc/xm-rtc2.c           "$QEMU_DIR/hw/misc/"
cp qemu/hw/misc/xm-vc8000d.c        "$QEMU_DIR/hw/misc/"
cp qemu/hw/misc/xm-vo2.c            "$QEMU_DIR/hw/misc/"
cp qemu/hw/misc/xm-dvr-vi.c         "$QEMU_DIR/hw/misc/"
cp qemu/hw/misc/xm-dvr-vpss.c       "$QEMU_DIR/hw/misc/"
cp qemu/hw/misc/xm-dvr-osd.c        "$QEMU_DIR/hw/misc/"
cp qemu/hw/misc/xm-h2.c             "$QEMU_DIR/hw/misc/"
cp qemu/hw/i2c/nvp6158.c            "$QEMU_DIR/hw/i2c/"
cp qemu/hw/i2c/tp2830.c             "$QEMU_DIR/hw/i2c/"
# QEMU's own DWC2 host and USB stick, fixed: a core soft reset that
# releases the port, an interrupt level per controller, and short
# mass-storage replies cut at the host's length (the DWC2 drivers round
# IN transfers up to whole packets)
cp qemu/hw/usb/hcd-dwc2.c qemu/hw/usb/hcd-dwc2.h qemu/hw/usb/dev-storage.c \
   "$QEMU_DIR/hw/usb/"
cp qemu/hw/gpio/xm510-gpio.c        "$QEMU_DIR/hw/gpio/"
cp qemu/hw/watchdog/arm-sp805.c     "$QEMU_DIR/hw/watchdog/"
cp qemu/hw/net/xm-dwmac.c           "$QEMU_DIR/hw/net/"
cp qemu/hw/arm/ambarella.c          "$QEMU_DIR/hw/arm/"
for f in $(cd qemu && find hw include -name 'amb-*' 2>/dev/null); do
    cp "qemu/$f" "$QEMU_DIR/$f"
done
cp qemu/hw/arm/goke.c               "$QEMU_DIR/hw/arm/"
cp qemu/include/hw/arm/goke.h       "$QEMU_DIR/include/hw/arm/"
cp qemu/hw/misc/gk-vic.c            "$QEMU_DIR/hw/misc/"
cp qemu/hw/misc/gk-timer.c          "$QEMU_DIR/hw/misc/"
cp qemu/hw/misc/gk-wdt.c            "$QEMU_DIR/hw/misc/"
cp qemu/hw/misc/gk-sflash.c         "$QEMU_DIR/hw/misc/"
cp qemu/hw/misc/gk-ephy.c           "$QEMU_DIR/hw/misc/"
cp qemu/hw/misc/gk-remap.c          "$QEMU_DIR/hw/misc/"
cp qemu/hw/misc/gk-dma.c            "$QEMU_DIR/hw/misc/"
cp qemu/hw/misc/gk-dsp.c            "$QEMU_DIR/hw/misc/"
cp qemu/hw/misc/gk-crypto.c         "$QEMU_DIR/hw/misc/"
# DES for gk-crypto.c and ingenic-des.c
cp qemu/hw/misc/soft-des.h          "$QEMU_DIR/hw/misc/"
cp qemu/hw/i2c/gk-idc.c             "$QEMU_DIR/hw/i2c/"
cp qemu/hw/arm/allwinner-v83x.c     "$QEMU_DIR/hw/arm/"
cp qemu/hw/arm/allwinner-cam.c      "$QEMU_DIR/hw/arm/"
for f in $(cd qemu && find hw include -name 'aw-*' 2>/dev/null); do
    cp "qemu/$f" "$QEMU_DIR/$f"
done
cp qemu/hw/arm/fullhan.c            "$QEMU_DIR/hw/arm/"
cp qemu/hw/arm/molchip.c            "$QEMU_DIR/hw/arm/"
for f in $(cd qemu && find hw include -name 'mc-*' 2>/dev/null); do
    mkdir -p "$QEMU_DIR/$(dirname "$f")"
    cp "qemu/$f" "$QEMU_DIR/$f"
done
for f in $(cd qemu && find hw include -name 'fh-*' 2>/dev/null); do
    cp "qemu/$f" "$QEMU_DIR/$f"
done
cp qemu/hw/arm/grainmedia.c qemu/hw/arm/grainmedia-gm8126.c \
                                    "$QEMU_DIR/hw/arm/"
cp qemu/hw/misc/mpeg4-enc.c.inc     "$QEMU_DIR/hw/misc/"
for f in $(cd qemu && find hw include -name 'gm-*' 2>/dev/null); do
    cp "qemu/$f" "$QEMU_DIR/$f"
done
cp qemu/hw/arm/rockchip.c           "$QEMU_DIR/hw/arm/"
for f in $(cd qemu && find hw include -name 'rk-*' 2>/dev/null); do
    cp "qemu/$f" "$QEMU_DIR/$f"
done
cp qemu/hw/arm/anyka.c              "$QEMU_DIR/hw/arm/"
cp qemu/include/hw/arm/anyka.h      "$QEMU_DIR/include/hw/arm/"
cp qemu/hw/misc/ak-sysctrl.c        "$QEMU_DIR/hw/misc/"
cp qemu/hw/misc/ak-l2.c             "$QEMU_DIR/hw/misc/"
cp qemu/hw/misc/ak-ddrc.c           "$QEMU_DIR/hw/misc/"
cp qemu/hw/misc/ak-av130-intc.c     "$QEMU_DIR/hw/misc/"
cp qemu/hw/misc/ak-isp.c            "$QEMU_DIR/hw/misc/"
cp qemu/hw/misc/ak-adda.c           "$QEMU_DIR/hw/misc/"
cp qemu/include/hw/misc/ak-sysctrl.h "$QEMU_DIR/include/hw/misc/"
cp qemu/hw/misc/ak-h8290.c          "$QEMU_DIR/hw/misc/"
cp qemu/include/hw/misc/ak-l2.h     "$QEMU_DIR/include/hw/misc/"
cp qemu/hw/char/ak-uart.c           "$QEMU_DIR/hw/char/"
cp qemu/hw/ssi/ak-spi.c             "$QEMU_DIR/hw/ssi/"
cp qemu/hw/ssi/ak-spinor.c          "$QEMU_DIR/hw/ssi/"
cp qemu/hw/ssi/ak-sfc.c             "$QEMU_DIR/hw/ssi/"
cp qemu/hw/gpio/ak-gpio.c           "$QEMU_DIR/hw/gpio/"
cp qemu/hw/usb/ak-usb.c             "$QEMU_DIR/hw/usb/"
cp qemu/hw/usb/hcd-musb.c           "$QEMU_DIR/hw/usb/"
cp qemu/include/hw/usb/hcd-musb.h   "$QEMU_DIR/include/hw/usb/"
cp qemu/hw/i2c/ak-i2c.c             "$QEMU_DIR/hw/i2c/"
cp qemu/hw/sd/ak-mci.c              "$QEMU_DIR/hw/sd/"
cp qemu/hw/arm/sigmastar.c          "$QEMU_DIR/hw/arm/"
cp qemu/include/hw/arm/sigmastar.h  "$QEMU_DIR/include/hw/arm/"
cp qemu/hw/misc/sstar-riu.c         "$QEMU_DIR/hw/misc/"
cp qemu/include/hw/misc/sstar-riu.h "$QEMU_DIR/include/hw/misc/"
cp qemu/include/hw/misc/sstar-xzdec.h "$QEMU_DIR/include/hw/misc/"
cp qemu/include/hw/misc/sstar-i6e-scl.h "$QEMU_DIR/include/hw/misc/"
cp qemu/include/hw/misc/sstar-iford-isp.h "$QEMU_DIR/include/hw/misc/"
cp qemu/include/hw/misc/sstar-gop.h "$QEMU_DIR/include/hw/misc/"
cp qemu/include/hw/misc/sstar-sim-net.h "$QEMU_DIR/include/hw/misc/"
cp qemu/include/hw/misc/sstar-i6e-divp.h "$QEMU_DIR/include/hw/misc/"
cp qemu/include/hw/misc/sstar-ifado-isp.h "$QEMU_DIR/include/hw/misc/"
cp qemu/hw/intc/sstar-intc.c        "$QEMU_DIR/hw/intc/"
cp qemu/hw/timer/sstar-timer.c      "$QEMU_DIR/hw/timer/"
cp qemu/hw/char/sstar-uart.c        "$QEMU_DIR/hw/char/"
cp qemu/hw/ssi/sstar-fsp.c          "$QEMU_DIR/hw/ssi/"
cp qemu/hw/ssi/sstar-mspi.c         "$QEMU_DIR/hw/ssi/"
cp qemu/include/hw/ssi/sstar-fsp.h  "$QEMU_DIR/include/hw/ssi/"
cp qemu/include/hw/ssi/sstar-mspi.h "$QEMU_DIR/include/hw/ssi/"
cp qemu/hw/dma/sstar-bdma.c         "$QEMU_DIR/hw/dma/"
cp qemu/hw/dma/sstar-movedma.c      "$QEMU_DIR/hw/dma/"
cp qemu/hw/net/sstar-emac.c         "$QEMU_DIR/hw/net/"
cp qemu/hw/display/mstar-ge.c       "$QEMU_DIR/hw/display/"
cp qemu/hw/display/mstar-disp.c     "$QEMU_DIR/hw/display/"
cp qemu/hw/usb/sstar-uhc.c          "$QEMU_DIR/hw/usb/"
cp qemu/hw/misc/sstar-vpu.c         "$QEMU_DIR/hw/misc/"
cp qemu/hw/misc/sstar-crypto.c      "$QEMU_DIR/hw/misc/"
cp qemu/hw/rtc/sstar-rtc.c          "$QEMU_DIR/hw/rtc/"
cp qemu/hw/rtc/sstar-rtcpwc.c       "$QEMU_DIR/hw/rtc/"
cp qemu/hw/misc/sstar-vip-gamma.c   "$QEMU_DIR/hw/misc/"
cp qemu/hw/misc/sstar-i3-isp.c      "$QEMU_DIR/hw/misc/"
cp qemu/include/hw/misc/sstar-i3-isp.h "$QEMU_DIR/include/hw/misc/"
cp qemu/hw/misc/sstar-i3-scl.c      "$QEMU_DIR/hw/misc/"
cp qemu/include/hw/misc/sstar-pattern.h "$QEMU_DIR/include/hw/misc/"
cp qemu/hw/misc/sstar-mfe.c         "$QEMU_DIR/hw/misc/"
cp qemu/hw/misc/sstar-mhe.c         "$QEMU_DIR/hw/misc/"
cp qemu/hw/misc/sstar-i3-jpe.c      "$QEMU_DIR/hw/misc/"
cp qemu/hw/misc/sstar-vhe.c         "$QEMU_DIR/hw/misc/"
cp qemu/hw/misc/sstar-wave5.c       "$QEMU_DIR/hw/misc/"
cp qemu/hw/misc/sstar-ive.c         "$QEMU_DIR/hw/misc/"
cp qemu/hw/misc/sstar-i6e-scl.c     "$QEMU_DIR/hw/misc/"
cp qemu/hw/misc/sstar-i6e-divp.c    "$QEMU_DIR/hw/misc/"
cp qemu/hw/misc/sstar-i6e-ipu.c     "$QEMU_DIR/hw/misc/"
cp qemu/hw/misc/sstar-m6-media.c    "$QEMU_DIR/hw/misc/"
cp qemu/include/hw/misc/sstar-jpeg.h "$QEMU_DIR/include/hw/misc/"
cp qemu/include/hw/misc/sstar-cabac.h "$QEMU_DIR/include/hw/misc/"
cp qemu/hw/i2c/sstar-i2c.c          "$QEMU_DIR/hw/i2c/"
cp qemu/hw/misc/sstar-venc.c        "$QEMU_DIR/hw/misc/"
cp qemu/hw/misc/sstar-isp.c         "$QEMU_DIR/hw/misc/"
cp qemu/hw/misc/sstar-vif.c         "$QEMU_DIR/hw/misc/"
cp qemu/hw/misc/sstar-xzdec.c       "$QEMU_DIR/hw/misc/"
cp qemu/hw/misc/sstar-iford-scl.c   "$QEMU_DIR/hw/misc/"
cp qemu/hw/misc/sstar-iford-isp.c   "$QEMU_DIR/hw/misc/"
cp qemu/hw/misc/sstar-ifado-isp.c   "$QEMU_DIR/hw/misc/"
cp qemu/hw/misc/sstar-ifado-ipu.c   "$QEMU_DIR/hw/misc/"
cp qemu/hw/misc/sstar-sim-net.c     "$QEMU_DIR/hw/misc/"
cp qemu/hw/misc/sstar-gop.c         "$QEMU_DIR/hw/misc/"
cp qemu/hw/misc/sstar-adclp.c       "$QEMU_DIR/hw/misc/"
cp qemu/hw/misc/sstar-jpe.c         "$QEMU_DIR/hw/misc/"
cp qemu/hw/misc/sstar-bach.c        "$QEMU_DIR/hw/misc/"
cp qemu/hw/misc/sstar-i3-bach.c     "$QEMU_DIR/hw/misc/"
cp qemu/hw/gpio/sstar-i3-gpio.c     "$QEMU_DIR/hw/gpio/"
cp qemu/hw/gpio/sstar-gpio.c        "$QEMU_DIR/hw/gpio/"
cp qemu/hw/sd/sstar-fcie.c          "$QEMU_DIR/hw/sd/"
cp qemu/hw/misc/sstar-cmdq.c        "$QEMU_DIR/hw/misc/"
cp qemu/hw/arm/novatek.c            "$QEMU_DIR/hw/arm/"
cp qemu/hw/arm/novatek-na51068.c    "$QEMU_DIR/hw/arm/"
cp qemu/hw/arm/nvt-bootrom.c        "$QEMU_DIR/hw/arm/"
cp qemu/include/hw/arm/nvt-bootrom.h "$QEMU_DIR/include/hw/arm/"
cp qemu/hw/arm/nvt-lzma.c           "$QEMU_DIR/hw/arm/"
cp qemu/hw/net/atbm-sdio.c          "$QEMU_DIR/hw/net/"
cp qemu/hw/net/atbm6441-sdio.c      "$QEMU_DIR/hw/net/"
# the WPA2-PSK authenticator the Wi-Fi models share (atbm-sdio.c for
# Ingenic, atbm-wifi.c for Xiongmai, mt7601u-wifi.c for Fullhan,
# rtl8733bu-wifi.c for Anyka)
cp qemu/hw/net/atbm-wpa.c qemu/hw/net/atbm-wpa.h "$QEMU_DIR/hw/net/"
for cfg in INGENIC XIONGMAI FULLHAN ANYKA; do
    if ! grep -q "CONFIG_$cfg', if_true: files('atbm-wpa.c')" \
            "$QEMU_DIR/hw/net/meson.build"; then
        echo "system_ss.add(when: 'CONFIG_$cfg', if_true: files('atbm-wpa.c'))" \
            >> "$QEMU_DIR/hw/net/meson.build"
        echo "  hw/net/meson.build: added atbm-wpa.c for $cfg"
    fi
done
if ! grep -q "atbm-sdio" "$QEMU_DIR/hw/net/meson.build"; then
    echo "system_ss.add(when: 'CONFIG_INGENIC', if_true: files('atbm-sdio.c'))" \
        >> "$QEMU_DIR/hw/net/meson.build"
    echo "  hw/net/meson.build: added atbm-sdio.c"
fi
cp qemu/hw/net/ws73-sdio.c          "$QEMU_DIR/hw/net/"
if ! grep -q "ws73-sdio" "$QEMU_DIR/hw/net/meson.build"; then
    echo "system_ss.add(when: 'CONFIG_ROCKCHIP_RV11XX', if_true: files('ws73-sdio.c'))" \
        >> "$QEMU_DIR/hw/net/meson.build"
    echo "  hw/net/meson.build: added ws73-sdio.c"
fi
if ! grep -q "atbm6441-sdio" "$QEMU_DIR/hw/net/meson.build"; then
    echo "system_ss.add(when: 'CONFIG_INGENIC', if_true: files('atbm6441-sdio.c'))" \
        >> "$QEMU_DIR/hw/net/meson.build"
    echo "  hw/net/meson.build: added atbm6441-sdio.c"
fi
cp qemu/include/hw/arm/novatek.h    "$QEMU_DIR/include/hw/arm/"
cp qemu/include/hw/arm/nvt-lzma.h   "$QEMU_DIR/include/hw/arm/"
cp qemu/hw/misc/nvt-top.c           "$QEMU_DIR/hw/misc/"
cp qemu/hw/misc/nvt-cg.c            "$QEMU_DIR/hw/misc/"
cp qemu/hw/misc/nvt-wdt.c           "$QEMU_DIR/hw/misc/"
cp qemu/hw/misc/nvt-otp.c           "$QEMU_DIR/hw/misc/"
cp qemu/hw/misc/nvt-rng.c           "$QEMU_DIR/hw/misc/"
cp qemu/hw/misc/nvt-pwm.c           "$QEMU_DIR/hw/misc/"
cp qemu/hw/misc/nvt-crypto.c        "$QEMU_DIR/hw/misc/"
cp qemu/hw/misc/nvt-hash.c          "$QEMU_DIR/hw/misc/"
cp qemu/hw/misc/nvt-rsa.c           "$QEMU_DIR/hw/misc/"
cp qemu/hw/misc/nvt-media.c         "$QEMU_DIR/hw/misc/"
cp qemu/hw/misc/nvt-pixel.c         "$QEMU_DIR/hw/misc/"
cp qemu/hw/misc/nvt-gfx.c           "$QEMU_DIR/hw/misc/"
cp qemu/hw/misc/nvt-ai.c            "$QEMU_DIR/hw/misc/"
cp qemu/hw/misc/nvt-md.c            "$QEMU_DIR/hw/misc/"
cp qemu/hw/misc/nvt-ive.c           "$QEMU_DIR/hw/misc/"
cp qemu/hw/misc/nvt-audio.c         "$QEMU_DIR/hw/misc/"
cp qemu/hw/misc/nvt-h26x.c          "$QEMU_DIR/hw/misc/"
cp qemu/include/hw/misc/nvt-pixel.h "$QEMU_DIR/include/hw/misc/"
cp qemu/include/hw/misc/nvt-gfx.h   "$QEMU_DIR/include/hw/misc/"
cp qemu/include/hw/misc/nvt-ai.h    "$QEMU_DIR/include/hw/misc/"
cp qemu/include/hw/misc/nvt-md.h    "$QEMU_DIR/include/hw/misc/"
cp qemu/include/hw/misc/nvt-ive.h   "$QEMU_DIR/include/hw/misc/"
cp qemu/include/hw/misc/nvt-cg.h    "$QEMU_DIR/include/hw/misc/"
cp qemu/include/hw/misc/nvt-h26x.h  "$QEMU_DIR/include/hw/misc/"
cp qemu/include/hw/misc/nvt-h26xdec-check.h "$QEMU_DIR/include/hw/misc/"
cp qemu/include/hw/misc/nvt-sce.h   "$QEMU_DIR/include/hw/misc/"
cp qemu/include/hw/misc/nvt-rows.h  "$QEMU_DIR/include/hw/misc/"
cp qemu/hw/misc/nvt-dai.c           "$QEMU_DIR/hw/misc/"
cp qemu/hw/misc/nvt-engine.c qemu/hw/misc/nvt-vpe-pix.c.inc "$QEMU_DIR/hw/misc/"
cp qemu/hw/misc/nvt-gm2d.c          "$QEMU_DIR/hw/misc/"
cp qemu/hw/misc/nvt-hdmi.c          "$QEMU_DIR/hw/misc/"
cp qemu/hw/misc/nvt-h26xdec.c qemu/hw/misc/nvt-h26xdec-check.c "$QEMU_DIR/hw/misc/"
cp qemu/hw/display/nvt-lcd300.c     "$QEMU_DIR/hw/display/"
cp qemu/hw/display/nvt-lcd210.c     "$QEMU_DIR/hw/display/"
cp qemu/hw/display/nvt-ide.c        "$QEMU_DIR/hw/display/"
cp qemu/hw/display/nvt-dsi.c        "$QEMU_DIR/hw/display/"
cp qemu/hw/timer/nvt-timer.c        "$QEMU_DIR/hw/timer/"
cp qemu/hw/timer/nvt-fttmr010.c     "$QEMU_DIR/hw/timer/"
cp qemu/hw/timer/nvt-hrtimer.c      "$QEMU_DIR/hw/timer/"
cp qemu/hw/gpio/nvt-ftgpio010.c      "$QEMU_DIR/hw/gpio/"
cp qemu/hw/i2c/nvt-ftiic010.c       "$QEMU_DIR/hw/i2c/"
cp qemu/hw/dma/nvt-ftdmac030.c      "$QEMU_DIR/hw/dma/"
cp qemu/hw/dma/nvt-ftdmac020.c      "$QEMU_DIR/hw/dma/"
cp qemu/hw/ssi/nvt-ftssp010.c       "$QEMU_DIR/hw/ssi/"
cp qemu/hw/misc/nvt-na51068-misc.c  "$QEMU_DIR/hw/misc/"
cp qemu/hw/misc/nvt-adc.c           "$QEMU_DIR/hw/misc/"
cp qemu/hw/misc/nvt-ddrc.c          "$QEMU_DIR/hw/misc/"
cp qemu/hw/misc/nvt-gzip.c          "$QEMU_DIR/hw/misc/"
cp qemu/hw/misc/nvt-hwcopy.c        "$QEMU_DIR/hw/misc/"
cp qemu/hw/misc/nvt-tse.c           "$QEMU_DIR/hw/misc/"
cp qemu/hw/misc/nvt-arb.c           "$QEMU_DIR/hw/misc/"
cp qemu/hw/misc/nvt-vcap316.c       "$QEMU_DIR/hw/misc/"
cp qemu/hw/misc/nvt-ir.c            "$QEMU_DIR/hw/misc/"
cp qemu/hw/gpio/nvt-gpio.c          "$QEMU_DIR/hw/gpio/"
cp qemu/hw/rtc/nvt-rtc.c            "$QEMU_DIR/hw/rtc/"
cp qemu/hw/rtc/rsm4337.c            "$QEMU_DIR/hw/rtc/"
# Xiongmai's NA51103 / NA51068 board chips: PoE PSE, HDMI receiver, 1-Wire
cp qemu/hw/misc/poe-pse.c qemu/hw/misc/lt8619c.c qemu/hw/misc/ds18b20.c \
   qemu/hw/misc/at24c-blocks.c \
                                    "$QEMU_DIR/hw/misc/"
cp qemu/hw/ssi/nvt-flash.c          "$QEMU_DIR/hw/ssi/"
cp qemu/hw/ssi/nvt-spi.c            "$QEMU_DIR/hw/ssi/"
cp qemu/hw/sd/nvt-sdio.c            "$QEMU_DIR/hw/sd/"
cp qemu/hw/net/nvt-eqos.c           "$QEMU_DIR/hw/net/"
cp qemu/hw/usb/nvt-usb.c            "$QEMU_DIR/hw/usb/"
cp qemu/hw/i2c/nvt-i2c.c            "$QEMU_DIR/hw/i2c/"
cp qemu/hw/i2c/neowine-alpu.c       "$QEMU_DIR/hw/i2c/"
cp qemu/hw/i2c/nextchip-nvp1104.c   "$QEMU_DIR/hw/i2c/"
cp qemu/hw/i2c/hisi-gpio-i2c.c      "$QEMU_DIR/hw/i2c/"
cp qemu/chardev/hisi-mcu.c          "$QEMU_DIR/chardev/"
cp qemu/include/hw/ssi/nvt-flash.h  "$QEMU_DIR/include/hw/ssi/"
cp qemu/include/hw/misc/hisi-fastboot.h "$QEMU_DIR/include/hw/misc/"
cp qemu/hw/misc/hisi-sysctl.c       "$QEMU_DIR/hw/misc/"
cp qemu/hw/misc/hisi-crg.c          "$QEMU_DIR/hw/misc/"
cp qemu/hw/misc/hisi-fmc.c          "$QEMU_DIR/hw/misc/"
cp qemu/hw/misc/hisi-himci.c        "$QEMU_DIR/hw/misc/"
cp qemu/hw/misc/hisi-regbank.c      "$QEMU_DIR/hw/misc/"
cp qemu/hw/misc/hisi-ipcm.c         "$QEMU_DIR/hw/misc/"
cp qemu/hw/pci-host/hisi-hi3520v100-pci.c "$QEMU_DIR/hw/pci-host/"
cp qemu/hw/ide/atp862x.c            "$QEMU_DIR/hw/ide/"
cp qemu/hw/misc/hisi-pwm.c          "$QEMU_DIR/hw/misc/"
cp qemu/hw/misc/hisi-aiao.c         "$QEMU_DIR/hw/misc/"
cp qemu/hw/audio/tlv320aic31.c      "$QEMU_DIR/hw/audio/"
cp qemu/hw/audio/nau88c10.c         "$QEMU_DIR/hw/audio/"
cp qemu/hw/misc/xm-aiao.c           "$QEMU_DIR/hw/misc/"
cp qemu/hw/misc/hisi-sfc350.c      "$QEMU_DIR/hw/misc/"
cp qemu/hw/misc/hisi-vedu.c qemu/hw/misc/hisi-vedu-xm.c.inc qemu/hw/misc/hisi-vedu-v100.c.inc "$QEMU_DIR/hw/misc/"
cp qemu/hw/misc/hisi-vpss.c         "$QEMU_DIR/hw/misc/"
cp qemu/hw/misc/hisi-vi.c           "$QEMU_DIR/hw/misc/"
cp qemu/hw/misc/hisi-vgs.c          "$QEMU_DIR/hw/misc/"
cp qemu/hw/misc/hisi-cipher.c       "$QEMU_DIR/hw/misc/"
cp qemu/hw/misc/hisi-viu.c          "$QEMU_DIR/hw/misc/"
cp qemu/hw/misc/hisi-vpss-v2.c      "$QEMU_DIR/hw/misc/"
cp qemu/hw/misc/hisi-vou.c          "$QEMU_DIR/hw/misc/"
cp qemu/hw/misc/hisi-hdmitx.c       "$QEMU_DIR/hw/misc/"
cp qemu/hw/misc/hisi-jpgd.c         "$QEMU_DIR/hw/misc/"
cp qemu/hw/misc/hisi-vdec.c         "$QEMU_DIR/hw/misc/"
cp qemu/hw/misc/hisi-tde.c          "$QEMU_DIR/hw/misc/"
cp qemu/hw/misc/hisi-vou-v100.c     "$QEMU_DIR/hw/misc/"
cp qemu/hw/misc/hisi-viu-v100.c     "$QEMU_DIR/hw/misc/"
# XMedia lotus SPC030 media (GK7206 xmorca): VI, VPSS, VGS
cp qemu/hw/misc/lotus-vi.c qemu/hw/misc/lotus-vpss.c qemu/hw/misc/lotus-vgs.c \
                                    "$QEMU_DIR/hw/misc/"
cp qemu/hw/misc/hisi-scene.c        "$QEMU_DIR/hw/misc/"
cp qemu/hw/misc/hisi-ive-npu.c      "$QEMU_DIR/hw/misc/"
cp qemu/hw/misc/hisi-ive-ops.c      "$QEMU_DIR/hw/misc/"
cp qemu/include/hw/misc/hisi-ive-ops.h "$QEMU_DIR/include/hw/misc/"
cp qemu/include/hw/misc/hisi-scene.h "$QEMU_DIR/include/hw/misc/"
cp qemu/include/hw/misc/hisi-viu.h "$QEMU_DIR/include/hw/misc/"
cp qemu/include/hw/misc/lotus-vpss.h "$QEMU_DIR/include/hw/misc/"
cp qemu/include/hw/misc/hisi-mipi-rx.h "$QEMU_DIR/include/hw/misc/"
cp qemu/hw/misc/hisi-mipi-rx.c      "$QEMU_DIR/hw/misc/"
cp qemu/hw/misc/hisi-rtc.c          "$QEMU_DIR/hw/misc/"
cp qemu/hw/misc/lotus-rtc.c         "$QEMU_DIR/hw/misc/"
cp qemu/hw/misc/lotus-wdt.c         "$QEMU_DIR/hw/misc/"
cp qemu/hw/misc/hisi-ive.c          "$QEMU_DIR/hw/misc/"
cp qemu/hw/misc/hisi-nnie.c         "$QEMU_DIR/hw/misc/"
cp qemu/hw/misc/hisi-hwrng.c        "$QEMU_DIR/hw/misc/"
cp qemu/hw/misc/hisi-fastboot.c     "$QEMU_DIR/hw/misc/"
cp qemu/hw/misc/hisi-gzip.c        "$QEMU_DIR/hw/misc/"
cp qemu/hw/misc/hisi-l2cache.c     "$QEMU_DIR/hw/misc/"
cp qemu/hw/misc/hisi-xmsp804.c     "$QEMU_DIR/hw/misc/"
cp qemu/hw/misc/hisi-ddrc-v1.c     "$QEMU_DIR/hw/misc/"
cp qemu/hw/net/hisi-femac.c         "$QEMU_DIR/hw/net/"
cp qemu/hw/net/hisi-gmac.c          "$QEMU_DIR/hw/net/"
cp qemu/hw/net/hisi-h2gmac.c        "$QEMU_DIR/hw/net/"
cp qemu/hw/net/hisi-hieth-sf.c      "$QEMU_DIR/hw/net/"
cp qemu/hw/net/ftgmac030.c          "$QEMU_DIR/hw/net/"
cp qemu/hw/i2c/hisi-i2c.c          "$QEMU_DIR/hw/i2c/"
cp qemu/hw/i2c/hisi-imx335.c       "$QEMU_DIR/hw/i2c/"
cp qemu/hw/i2c/hisi-imx307.c       "$QEMU_DIR/hw/i2c/"
cp qemu/hw/i2c/hisi-imx291.c       "$QEMU_DIR/hw/i2c/"
cp qemu/hw/i2c/hisi-imx585.c       "$QEMU_DIR/hw/i2c/"
cp qemu/hw/i2c/hisi-imx415.c       "$QEMU_DIR/hw/i2c/"
cp qemu/hw/i2c/hisi-imx385.c       "$QEMU_DIR/hw/i2c/"
cp qemu/hw/i2c/hisi-f37.c          "$QEMU_DIR/hw/i2c/"
cp qemu/include/hw/i2c/hisi-soi.h   "$QEMU_DIR/include/hw/i2c/"
cp qemu/include/hw/i2c/image-sensor.h "$QEMU_DIR/include/hw/i2c/"
cp qemu/hw/i2c/image-sensor.c       "$QEMU_DIR/hw/i2c/"
cp qemu/hw/i2c/imx323.c             "$QEMU_DIR/hw/i2c/"
cp qemu/hw/i2c/os04d10.c            "$QEMU_DIR/hw/i2c/"
cp qemu/hw/i2c/ms32006.c            "$QEMU_DIR/hw/i2c/"
cp qemu/hw/i2c/hisi-sp2305.c       "$QEMU_DIR/hw/i2c/"
cp qemu/hw/i2c/hisi-mis2006.c      "$QEMU_DIR/hw/i2c/"
cp qemu/hw/i2c/hisi-nvp6124b.c     "$QEMU_DIR/hw/i2c/"
cp qemu/hw/i2c/hisi-smartsens.c    "$QEMU_DIR/hw/i2c/"
cp qemu/hw/i2c/axera-ov-sensor.c   "$QEMU_DIR/hw/i2c/"
cp qemu/hw/i2c/axera-pcal6416a.c   "$QEMU_DIR/hw/i2c/"
cp qemu/hw/i2c/sensor-sync.c       "$QEMU_DIR/hw/i2c/"
cp qemu/include/hw/i2c/sensor-sync.h "$QEMU_DIR/include/hw/i2c/"
cp qemu/hw/i2c/galaxycore.c        "$QEMU_DIR/hw/i2c/"
cp qemu/hw/i2c/ov2710.c            "$QEMU_DIR/hw/i2c/"
cp qemu/hw/i2c/ov9715.c            "$QEMU_DIR/hw/i2c/"
cp qemu/hw/i2c/imx577.c            "$QEMU_DIR/hw/i2c/"
cp qemu/hw/i2c/imagedesign-mis.c   "$QEMU_DIR/hw/i2c/"
cp qemu/hw/i2c/hisi-i2c-v1.c       "$QEMU_DIR/hw/i2c/"
cp qemu/hw/i2c/hisi-i2c-dw.c       "$QEMU_DIR/hw/i2c/"
cp qemu/hw/i2c/dw-i2c.c            "$QEMU_DIR/hw/i2c/"
cp qemu/hw/ssi/hisi-spi.c          "$QEMU_DIR/hw/ssi/"
cp qemu/hw/ssi/hisi-imx122.c       "$QEMU_DIR/hw/ssi/"
cp qemu/hw/ssi/an41908.c            "$QEMU_DIR/hw/ssi/"
cp qemu/hw/arm/axera.c              "$QEMU_DIR/hw/arm/"
cp qemu/include/hw/arm/axera.h      "$QEMU_DIR/include/hw/arm/"
cp qemu/hw/misc/axera-eip130.c      "$QEMU_DIR/hw/misc/"
cp qemu/include/hw/misc/axera-eip130.h "$QEMU_DIR/include/hw/misc/"
cp qemu/hw/misc/axera-pllc.c        "$QEMU_DIR/hw/misc/"
cp qemu/include/hw/misc/axera-pllc.h "$QEMU_DIR/include/hw/misc/"
cp qemu/hw/misc/axera-vcmd.c        "$QEMU_DIR/hw/misc/"
cp qemu/include/hw/misc/axera-vcmd.h "$QEMU_DIR/include/hw/misc/"
cp qemu/hw/misc/axera-dw-spi.c      "$QEMU_DIR/hw/misc/"
cp qemu/include/hw/misc/axera-dw-spi.h "$QEMU_DIR/include/hw/misc/"
cp qemu/hw/misc/axera-spi-nor.c      "$QEMU_DIR/hw/misc/"
cp qemu/include/hw/misc/axera-spi-nor.h "$QEMU_DIR/include/hw/misc/"
cp qemu/hw/misc/axera-bl1-timer.c   "$QEMU_DIR/hw/misc/"
cp qemu/include/hw/misc/axera-bl1-timer.h "$QEMU_DIR/include/hw/misc/"
cp qemu/hw/misc/axera-ddr-pll.c   "$QEMU_DIR/hw/misc/"
cp qemu/include/hw/misc/axera-ddr-pll.h "$QEMU_DIR/include/hw/misc/"
cp qemu/hw/misc/axera-ax620u-ddr-pll.c   "$QEMU_DIR/hw/misc/"
cp qemu/include/hw/misc/axera-ax620u-ddr-pll.h "$QEMU_DIR/include/hw/misc/"
cp qemu/hw/misc/axera-ax620u-smp-wake.c   "$QEMU_DIR/hw/misc/"
cp qemu/include/hw/misc/axera-ax620u-smp-wake.h "$QEMU_DIR/include/hw/misc/"
cp qemu/hw/misc/axera-ax620u-clkrst.c   "$QEMU_DIR/hw/misc/"
cp qemu/include/hw/misc/axera-ax620u-clkrst.h "$QEMU_DIR/include/hw/misc/"
cp qemu/hw/misc/axera-spi-nand.c    "$QEMU_DIR/hw/misc/"
cp qemu/include/hw/misc/axera-spi-nand.h "$QEMU_DIR/include/hw/misc/"
cp qemu/hw/misc/axera-ddr-phy.c    "$QEMU_DIR/hw/misc/"
cp qemu/include/hw/misc/axera-ddr-phy.h "$QEMU_DIR/include/hw/misc/"
cp qemu/hw/misc/axera-dmaper.c     "$QEMU_DIR/hw/misc/"
cp qemu/include/hw/misc/axera-dmaper.h "$QEMU_DIR/include/hw/misc/"
cp qemu/hw/misc/axera-i2s.c        "$QEMU_DIR/hw/misc/"
cp qemu/include/hw/misc/axera-i2s.h "$QEMU_DIR/include/hw/misc/"
cp qemu/hw/misc/axera-dma-checksum.c "$QEMU_DIR/hw/misc/"
cp qemu/include/hw/misc/axera-dma-checksum.h "$QEMU_DIR/include/hw/misc/"
cp qemu/hw/misc/axera-gzipd.c       "$QEMU_DIR/hw/misc/"
cp qemu/include/hw/misc/axera-gzipd.h "$QEMU_DIR/include/hw/misc/"
cp qemu/hw/misc/axera-axi-dmac.c    "$QEMU_DIR/hw/misc/"
cp qemu/include/hw/misc/axera-axi-dmac.h "$QEMU_DIR/include/hw/misc/"
cp qemu/hw/misc/axera-wdt.c         "$QEMU_DIR/hw/misc/"
cp qemu/include/hw/misc/axera-wdt.h "$QEMU_DIR/include/hw/misc/"
cp qemu/hw/net/axera-eqos.c         "$QEMU_DIR/hw/net/"
cp qemu/hw/rtc/axera-rtc.c          "$QEMU_DIR/hw/rtc/"
cp qemu/hw/misc/axera-vin.c         "$QEMU_DIR/hw/misc/"
cp qemu/hw/misc/axera-ivps-engine.c "$QEMU_DIR/hw/misc/"
cp qemu/hw/misc/axera-npu.c "$QEMU_DIR/hw/misc/"
cp qemu/hw/misc/axera-scene.h qemu/hw/misc/axera-isp.h qemu/hw/misc/aw-vinc-logo.h "$QEMU_DIR/hw/misc/"
cp qemu/hw/misc/axera-fbuf.c "$QEMU_DIR/hw/misc/"
cp qemu/include/hw/misc/axera-fbuf.h "$QEMU_DIR/include/hw/misc/"
cp qemu/include/hw/misc/sstar-pattern.h "$QEMU_DIR/include/hw/misc/"

# Apply patches to upstream QEMU files
for p in qemu/patches/*.patch; do
    [ -f "$p" ] && (cd "$QEMU_DIR" && git apply --check "../$p" 2>/dev/null && git apply "../$p") || true
done

# ── 3. Patch build system ──────────────────────────────────────────────
echo "Patching build system..."

# hw/arm/Kconfig
if ! grep -q HISILICON "$QEMU_DIR/hw/arm/Kconfig"; then
    cat >> "$QEMU_DIR/hw/arm/Kconfig" <<'KCONFIG'

config HISILICON
    bool
    default y
    depends on TCG && ARM
    select ARM_GIC
    select PL190
    select PL011
    select ARM_TIMER
    select PL061
    select HISI_SPI
    select PL080
    select UNIMP
    select SDHCI
    select HISI_MISC
    select HISI_FEMAC
    select HISI_GMAC
    select HISI_HIETH_SF
    select XM_DWMAC
    select I2C
    select BITBANG_I2C
    select HISI_I2C
    select CMSDK_APB_WATCHDOG
    select PFLASH_CFI02
    select SPLIT_IRQ
    select AHCI_SYSBUS
    select USB_EHCI_SYSBUS
    select USB_OHCI_SYSBUS
    select USB_XHCI_SYSBUS
KCONFIG
    echo "  patched hw/arm/Kconfig"
else
    # Existing tree may still have "select PL022" from an older setup.sh
    # — swap it for HISI_SPI inside the HISILICON block only.
    if grep -q '^    select PL022$' "$QEMU_DIR/hw/arm/Kconfig"; then
        sed -i '/^config HISILICON$/,/^$/ s/^    select PL022$/    select HISI_SPI/' \
            "$QEMU_DIR/hw/arm/Kconfig"
        echo "  hw/arm/Kconfig: swapped PL022 -> HISI_SPI in HISILICON block"
    else
        echo "  hw/arm/Kconfig already patched"
    fi
    # DVR/NVR additions: HISI_GMAC + HISI_HIETH_SF + AHCI / USB sysbus, and
    # XM_DWMAC, the Hi3521V100/Hi3520AV100 TOE GMAC.
    for sym in HISI_GMAC HISI_HIETH_SF AHCI_SYSBUS USB_EHCI_SYSBUS USB_OHCI_SYSBUS USB_XHCI_SYSBUS XM_DWMAC; do
        if ! awk '/^config HISILICON$/,/^$/' "$QEMU_DIR/hw/arm/Kconfig" \
                | grep -q "select $sym"; then
            sed -i "/^config HISILICON$/,/^$/ {
                /^    select CMSDK_APB_WATCHDOG$/ a\\    select $sym
            }" "$QEMU_DIR/hw/arm/Kconfig"
            echo "  hw/arm/Kconfig: added select $sym to HISILICON"
        fi
    done
fi

# hw/arm/meson.build
if ! grep -q hisilicon "$QEMU_DIR/hw/arm/meson.build"; then
    echo "arm_ss.add(when: 'CONFIG_HISILICON', if_true: files('hisilicon.c'))" \
        >> "$QEMU_DIR/hw/arm/meson.build"
    echo "  patched hw/arm/meson.build"
else
    echo "  hw/arm/meson.build already patched"
fi
# Hi3520 V100: parallel NOR, two DDRs; a machine file of its own
if ! grep -q "'hisilicon-hi3520v100.c'" "$QEMU_DIR/hw/arm/meson.build"; then
    echo "arm_ss.add(when: 'CONFIG_HISILICON', if_true: files('hisilicon-hi3520v100.c'))" \
        >> "$QEMU_DIR/hw/arm/meson.build"
    echo "  hw/arm/meson.build: added hisilicon-hi3520v100.c"
fi
if ! awk '/^config HISILICON$/,/^$/' "$QEMU_DIR/hw/arm/Kconfig" \
        | grep -q "select PFLASH_CFI02"; then
    sed -i "/^config HISILICON$/,/^$/ {
        /^    select CMSDK_APB_WATCHDOG$/ a\\    select PFLASH_CFI02
    }" "$QEMU_DIR/hw/arm/Kconfig"
    echo "  hw/arm/Kconfig: added select PFLASH_CFI02 to HISILICON"
fi
if ! awk '/^config HISILICON$/,/^$/' "$QEMU_DIR/hw/arm/Kconfig" \
        | grep -q "select SPLIT_IRQ"; then
    sed -i "/^config HISILICON$/,/^$/ {
        /^    select PFLASH_CFI02$/ a\\    select SPLIT_IRQ
    }" "$QEMU_DIR/hw/arm/Kconfig"
    echo "  hw/arm/Kconfig: added select SPLIT_IRQ to HISILICON"
fi
if ! awk '/^config HISILICON$/,/^$/' "$QEMU_DIR/hw/arm/Kconfig" \
        | grep -q "select BITBANG_I2C"; then
    sed -i "/^config HISILICON$/,/^$/ {
        /^    select SPLIT_IRQ$/ a\\    select BITBANG_I2C
    }" "$QEMU_DIR/hw/arm/Kconfig"
    echo "  hw/arm/Kconfig: added select BITBANG_I2C to HISILICON"
fi
# its PCI host (SATA on the bus)
if ! awk '/^config HISILICON$/,/^$/' "$QEMU_DIR/hw/arm/Kconfig" \
        | grep -q "select PCI$"; then
    sed -i "/^config HISILICON$/,/^$/ {
        /^    select BITBANG_I2C$/ a\\    select PCI
    }" "$QEMU_DIR/hw/arm/Kconfig"
    echo "  hw/arm/Kconfig: added select PCI to HISILICON"
fi
# and the Acard ATP862x SATA controller on it (AHCI, patch 0033)
if ! awk '/^config HISILICON$/,/^$/' "$QEMU_DIR/hw/arm/Kconfig" \
        | grep -q "select AHCI_ICH9"; then
    sed -i "/^config HISILICON$/,/^$/ {
        /^    select PCI$/ a\\    select AHCI_ICH9
    }" "$QEMU_DIR/hw/arm/Kconfig"
    echo "  hw/arm/Kconfig: added select AHCI_ICH9 to HISILICON"
fi
if ! grep -q "'atp862x.c'" "$QEMU_DIR/hw/ide/meson.build"; then
    echo "system_ss.add(when: ['CONFIG_HISILICON', 'CONFIG_AHCI_ICH9'], if_true: files('atp862x.c'))" \
        >> "$QEMU_DIR/hw/ide/meson.build"
    echo "  hw/ide/meson.build: added atp862x.c"
fi
if ! grep -q "'hisi-hi3520v100-pci.c'" "$QEMU_DIR/hw/pci-host/meson.build"; then
    echo "system_ss.add(when: ['CONFIG_HISILICON', 'CONFIG_PCI'], if_true: files('hisi-hi3520v100-pci.c'))" \
        >> "$QEMU_DIR/hw/pci-host/meson.build"
    echo "  hw/pci-host/meson.build: added hisi-hi3520v100-pci.c"
fi

# Xiongmai XM510/XM530/XM550: a family of its own (hw/arm/xiongmai.c), not
# HiSilicon-derived silicon. One guarded append serves a fresh tree and an
# existing one alike, since nothing here predates it.
if ! grep -q "^config XIONGMAI$" "$QEMU_DIR/hw/arm/Kconfig"; then
    cat >> "$QEMU_DIR/hw/arm/Kconfig" <<'KCONFIG'

config XIONGMAI
    bool
    default y
    depends on TCG && ARM
    select PL190
    select PL011
    select ARM_TIMER
    select CMSDK_APB_WATCHDOG
    select HISI_MISC
    select SDHCI
    select I2C
    select HISI_I2C
    select XM_DWMAC
    select USB_DWC2
KCONFIG
    echo "  hw/arm/Kconfig: added XIONGMAI"
fi
# The DWMAC model serves Goke too: its own symbol, selected by both.
if ! grep -q "^config XM_DWMAC$" "$QEMU_DIR/hw/net/Kconfig"; then
    printf '\nconfig XM_DWMAC\n    bool\n' >> "$QEMU_DIR/hw/net/Kconfig"
    echo "  hw/net/Kconfig: added XM_DWMAC"
fi
if ! sed -n '/^config XIONGMAI$/,/^$/p' "$QEMU_DIR/hw/arm/Kconfig" | grep -q XM_DWMAC; then
    sed -i '/^config XIONGMAI$/,/^$/ s/^    select HISI_I2C$/    select HISI_I2C\n    select XM_DWMAC/' \
        "$QEMU_DIR/hw/arm/Kconfig"
    echo "  hw/arm/Kconfig: XIONGMAI selects XM_DWMAC"
fi
# The second generation's DWC2 USB host (the upstream model, as raspi's).
if ! sed -n '/^config XIONGMAI$/,/^$/p' "$QEMU_DIR/hw/arm/Kconfig" | grep -q USB_DWC2; then
    sed -i '/^config XIONGMAI$/,/^$/ s/^    select XM_DWMAC$/    select XM_DWMAC\n    select USB_DWC2/' \
        "$QEMU_DIR/hw/arm/Kconfig"
    echo "  hw/arm/Kconfig: XIONGMAI selects USB_DWC2"
fi
# The DVRs / NVRs: SATA (AHCI), xm_dma.ko's PL330, the bit-banged I2C
# EEPROM (at24c.ko)
for k in AHCI_SYSBUS PL330 BITBANG_I2C AT24C; do
    if ! sed -n '/^config XIONGMAI$/,/^$/p' "$QEMU_DIR/hw/arm/Kconfig" | grep -q "select $k$"; then
        sed -i '/^config XIONGMAI$/,/^$/ s/^    select USB_DWC2$/    select USB_DWC2\n    select '"$k"'/' \
            "$QEMU_DIR/hw/arm/Kconfig"
        echo "  hw/arm/Kconfig: XIONGMAI selects $k"
    fi
done
if ! grep -q sstar-wave5 "$QEMU_DIR/hw/misc/meson.build"; then
    echo "system_ss.add(when: 'CONFIG_SIGMASTAR', if_true: files('sstar-wave5.c', 'sstar-mhe.c', 'sstar-ive.c', 'sstar-i6e-scl.c', 'sstar-i6e-divp.c', 'sstar-i6e-ipu.c', 'sstar-m6-media.c', 'hevc-enc.c'))" \
        >> "$QEMU_DIR/hw/misc/meson.build"
    echo "  hw/misc/meson.build: added sstar-wave5.c"
fi
if ! grep -q xm-sfc "$QEMU_DIR/hw/misc/meson.build"; then
    echo "system_ss.add(when: 'CONFIG_XIONGMAI', if_true: files('xm-sfc.c'))" \
        >> "$QEMU_DIR/hw/misc/meson.build"
    echo "  hw/misc/meson.build: added xm-sfc.c"
fi
if ! grep -q xm-sysctl "$QEMU_DIR/hw/misc/meson.build"; then
    echo "system_ss.add(when: 'CONFIG_XIONGMAI', if_true: files('xm-sysctl.c'))" \
        >> "$QEMU_DIR/hw/misc/meson.build"
    echo "  hw/misc/meson.build: added xm-sysctl.c"
fi
if ! grep -q xm-ddrc "$QEMU_DIR/hw/misc/meson.build"; then
    echo "system_ss.add(when: 'CONFIG_XIONGMAI', if_true: files('xm-ddrc.c'))" \
        >> "$QEMU_DIR/hw/misc/meson.build"
    echo "  hw/misc/meson.build: added xm-ddrc.c"
fi
if ! grep -q xm-umctl2 "$QEMU_DIR/hw/misc/meson.build"; then
    echo "system_ss.add(when: 'CONFIG_XIONGMAI', if_true: files('xm-umctl2.c'))" \
        >> "$QEMU_DIR/hw/misc/meson.build"
    echo "  hw/misc/meson.build: added xm-umctl2.c"
fi
if ! grep -q xm-isp2 "$QEMU_DIR/hw/misc/meson.build"; then
    echo "system_ss.add(when: 'CONFIG_XIONGMAI', if_true: files('xm-isp2.c'))" \
        >> "$QEMU_DIR/hw/misc/meson.build"
    echo "  hw/misc/meson.build: added xm-isp2.c"
fi
if ! grep -q xm-vimu "$QEMU_DIR/hw/misc/meson.build"; then
    echo "system_ss.add(when: 'CONFIG_XIONGMAI', if_true: files('xm-vimu.c', 'xm-vta.c'))" \
        >> "$QEMU_DIR/hw/misc/meson.build"
    echo "  hw/misc/meson.build: added xm-vimu.c"
fi
if ! grep -q xm-dmac "$QEMU_DIR/hw/misc/meson.build"; then
    echo "system_ss.add(when: 'CONFIG_XIONGMAI', if_true: files('xm-dmac.c'))" \
        >> "$QEMU_DIR/hw/misc/meson.build"
    echo "  hw/misc/meson.build: added xm-dmac.c"
fi
if ! grep -q xm-osd "$QEMU_DIR/hw/misc/meson.build"; then
    echo "system_ss.add(when: 'CONFIG_XIONGMAI', if_true: files('xm-osd.c'))" \
        >> "$QEMU_DIR/hw/misc/meson.build"
    echo "  hw/misc/meson.build: added xm-osd.c"
fi
# the USB MT7601U dongle: the FH8856V100 board of OpenIPC/firmware#3270
if ! grep -q "mt7601u-wifi.c" "$QEMU_DIR/hw/usb/meson.build"; then
    echo "system_ss.add(when: 'CONFIG_FULLHAN', if_true: files('mt7601u-wifi.c'))" \
        >> "$QEMU_DIR/hw/usb/meson.build"
    echo "  hw/usb/meson.build: added mt7601u-wifi.c"
fi
# the USB RTL8733BU dongle: the AK3918AV100 oQo ICF001 (OpenIPC/majestic#525)
if ! grep -q "rtl8733bu-wifi.c" "$QEMU_DIR/hw/usb/meson.build"; then
    echo "system_ss.add(when: 'CONFIG_ANYKA', if_true: [files('rtl8733bu-wifi.c'), zlib])" \
        >> "$QEMU_DIR/hw/usb/meson.build"
    echo "  hw/usb/meson.build: added rtl8733bu-wifi.c"
fi
# the USB AltoBeam dongle: Xiongmai and Goke boards, and the Ingenic T31's
# DWC2 host (OpenIPC/firmware#1655's ATBM6012B-X)
for cfg in XIONGMAI INGENIC; do
    if ! grep -q "CONFIG_$cfg', if_true: files('atbm-wifi.c')" \
            "$QEMU_DIR/hw/usb/meson.build"; then
        echo "system_ss.add(when: 'CONFIG_$cfg', if_true: files('atbm-wifi.c'))" \
            >> "$QEMU_DIR/hw/usb/meson.build"
        echo "  hw/usb/meson.build: added atbm-wifi.c for $cfg"
    fi
done
# the USB AIC8800 dongle: Novatek NT9856x boards (the Reolink E1 Pro)
if ! grep -q nvt-aic8800-wifi "$QEMU_DIR/hw/usb/meson.build"; then
    echo "system_ss.add(when: 'CONFIG_NOVATEK', if_true: files('nvt-aic8800-wifi.c'))" \
        >> "$QEMU_DIR/hw/usb/meson.build"
    echo "  hw/usb/meson.build: added nvt-aic8800-wifi.c"
fi
if ! grep -q jpeg-enc "$QEMU_DIR/hw/misc/meson.build"; then
    echo "system_ss.add(when: 'CONFIG_XIONGMAI', if_true: files('jpeg-enc.c'))" \
        >> "$QEMU_DIR/hw/misc/meson.build"
    echo "  hw/misc/meson.build: added jpeg-enc.c"
fi
if ! grep -q xm-jpeg "$QEMU_DIR/hw/misc/meson.build"; then
    echo "system_ss.add(when: 'CONFIG_XIONGMAI', if_true: files('xm-jpeg.c'))" \
        >> "$QEMU_DIR/hw/misc/meson.build"
    echo "  hw/misc/meson.build: added xm-jpeg.c"
fi
if ! grep -q xm-nn "$QEMU_DIR/hw/misc/meson.build"; then
    echo "system_ss.add(when: 'CONFIG_XIONGMAI', if_true: files('xm-nn.c'))" \
        >> "$QEMU_DIR/hw/misc/meson.build"
    echo "  hw/misc/meson.build: added xm-nn.c"
fi
if ! grep -q xm-ptz-head "$QEMU_DIR/hw/misc/meson.build"; then
    echo "system_ss.add(when: 'CONFIG_XIONGMAI', if_true: files('xm-ptz-head.c'))" \
        >> "$QEMU_DIR/hw/misc/meson.build"
    echo "  hw/misc/meson.build: added xm-ptz-head.c"
fi
if ! grep -q xm-fft "$QEMU_DIR/hw/misc/meson.build"; then
    echo "system_ss.add(when: 'CONFIG_XIONGMAI', if_true: files('xm-fft.c'))" \
        >> "$QEMU_DIR/hw/misc/meson.build"
    echo "  hw/misc/meson.build: added xm-fft.c"
fi
if ! grep -q "'xm-vo.c'" "$QEMU_DIR/hw/misc/meson.build"; then
    echo "system_ss.add(when: 'CONFIG_XIONGMAI', if_true: files('xm-vo.c'))" \
        >> "$QEMU_DIR/hw/misc/meson.build"
    echo "  hw/misc/meson.build: added xm-vo.c"
fi
if ! grep -q xm-audio "$QEMU_DIR/hw/misc/meson.build"; then
    echo "system_ss.add(when: 'CONFIG_XIONGMAI', if_true: files('xm-audio.c'))" \
        >> "$QEMU_DIR/hw/misc/meson.build"
    echo "  hw/misc/meson.build: added xm-audio.c"
fi
if ! grep -q xm-hevc "$QEMU_DIR/hw/misc/meson.build"; then
    echo "system_ss.add(when: 'CONFIG_XIONGMAI', if_true: files('xm-hevc.c', 'hevc-enc.c'))" \
        >> "$QEMU_DIR/hw/misc/meson.build"
    echo "  hw/misc/meson.build: added xm-hevc.c, hevc-enc.c"
fi
if ! grep -q xm-h1 "$QEMU_DIR/hw/misc/meson.build"; then
    echo "system_ss.add(when: 'CONFIG_XIONGMAI', if_true: files('xm-h1.c'))" \
        >> "$QEMU_DIR/hw/misc/meson.build"
    echo "  hw/misc/meson.build: added xm-h1.c"
fi
if ! grep -q hantro-h264 "$QEMU_DIR/hw/misc/meson.build"; then
    echo "system_ss.add(when: 'CONFIG_XIONGMAI', if_true: files('hantro-h264.c'))" \
        >> "$QEMU_DIR/hw/misc/meson.build"
    echo "  hw/misc/meson.build: added hantro-h264.c"
fi
# the file name in full: "xm-vi" alone also matches xm-vimu.c's line
if ! grep -q "'xm-vi.c'" "$QEMU_DIR/hw/misc/meson.build"; then
    echo "system_ss.add(when: 'CONFIG_XIONGMAI', if_true: files('xm-vi.c'))" \
        >> "$QEMU_DIR/hw/misc/meson.build"
    echo "  hw/misc/meson.build: added xm-vi.c"
fi
if ! grep -q xm-rtc2 "$QEMU_DIR/hw/misc/meson.build"; then
    echo "system_ss.add(when: 'CONFIG_XIONGMAI', if_true: files('xm-rtc2.c', 'xm-vo2.c', 'xm-dvr-vi.c', 'xm-dvr-vpss.c', 'xm-h2.c', 'xm-dvr-osd.c'))" \
        >> "$QEMU_DIR/hw/misc/meson.build"
    echo "  hw/misc/meson.build: added the DVR / NVR blocks"
fi
# xm-vc8000d decodes H.264 / HEVC with libavcodec when it is there
if ! grep -q XM_VC8000D_LIBAVCODEC "$QEMU_DIR/hw/misc/meson.build"; then
    cat >> "$QEMU_DIR/hw/misc/meson.build" <<'EOF'
xm_avcodec = dependency('libavcodec', version: '>=58', required: false)
xm_avutil = dependency('libavutil', version: '>=56', required: false)
if xm_avcodec.found() and xm_avutil.found()
  system_ss.add(when: 'CONFIG_XIONGMAI', if_true: [files('xm-vc8000d.c'),
    xm_avcodec, xm_avutil,
    declare_dependency(compile_args: '-DXM_VC8000D_LIBAVCODEC')])
else
  system_ss.add(when: 'CONFIG_XIONGMAI', if_true: files('xm-vc8000d.c'))
endif
EOF
    echo "  hw/misc/meson.build: added xm-vc8000d.c"
fi
# ingenic-vc8000d (A1) embeds it as its decoder core
if ! grep -q "CONFIG_INGENIC', if_true: \\[files('xm-vc8000d.c')" \
        "$QEMU_DIR/hw/misc/meson.build"; then
    cat >> "$QEMU_DIR/hw/misc/meson.build" <<'EOF'
if xm_avcodec.found() and xm_avutil.found()
  system_ss.add(when: 'CONFIG_INGENIC', if_true: [files('xm-vc8000d.c'),
    xm_avcodec, xm_avutil,
    declare_dependency(compile_args: '-DXM_VC8000D_LIBAVCODEC')])
else
  system_ss.add(when: 'CONFIG_INGENIC', if_true: [files('xm-vc8000d.c')])
endif
EOF
    echo "  hw/misc/meson.build: xm-vc8000d.c for INGENIC too"
fi
if ! grep -q tp2830 "$QEMU_DIR/hw/i2c/meson.build"; then
    echo "system_ss.add(when: 'CONFIG_XIONGMAI', if_true: files('tp2830.c', 'nvp6158.c'))" \
        >> "$QEMU_DIR/hw/i2c/meson.build"
    echo "  hw/i2c/meson.build: added tp2830.c, nvp6158.c"
fi
if ! grep -q xm-gpio "$QEMU_DIR/hw/gpio/meson.build"; then
    echo "system_ss.add(when: 'CONFIG_XIONGMAI', if_true: files('xm-gpio.c'))" \
        >> "$QEMU_DIR/hw/gpio/meson.build"
    echo "  hw/gpio/meson.build: added xm-gpio.c"
fi
if ! grep -q xm510-gpio "$QEMU_DIR/hw/gpio/meson.build"; then
    echo "system_ss.add(when: 'CONFIG_XIONGMAI', if_true: files('xm510-gpio.c'))" \
        >> "$QEMU_DIR/hw/gpio/meson.build"
    echo "  hw/gpio/meson.build: added xm510-gpio.c"
fi
if ! grep -q arm-sp805 "$QEMU_DIR/hw/watchdog/meson.build"; then
    echo "system_ss.add(when: 'CONFIG_XIONGMAI', if_true: files('arm-sp805.c'))" \
        >> "$QEMU_DIR/hw/watchdog/meson.build"
    echo "  hw/watchdog/meson.build: added arm-sp805.c"
fi
if ! grep -q xm-i2c "$QEMU_DIR/hw/i2c/meson.build"; then
    echo "system_ss.add(when: 'CONFIG_XIONGMAI', if_true: files('xm-i2c.c'))" \
        >> "$QEMU_DIR/hw/i2c/meson.build"
    echo "  hw/i2c/meson.build: added xm-i2c.c"
fi
if ! grep -q xm-sensor "$QEMU_DIR/hw/i2c/meson.build"; then
    echo "system_ss.add(when: 'CONFIG_XIONGMAI', if_true: files('xm-sensor.c'))" \
        >> "$QEMU_DIR/hw/i2c/meson.build"
    echo "  hw/i2c/meson.build: added xm-sensor.c"
fi
if ! grep -q xm-dwmac "$QEMU_DIR/hw/net/meson.build"; then
    echo "system_ss.add(when: 'CONFIG_XM_DWMAC', if_true: files('xm-dwmac.c'))" \
        >> "$QEMU_DIR/hw/net/meson.build"
    echo "  hw/net/meson.build: added xm-dwmac.c"
elif grep -q "CONFIG_XIONGMAI', if_true: files('xm-dwmac.c')" "$QEMU_DIR/hw/net/meson.build"; then
    sed -i "s/CONFIG_XIONGMAI', if_true: files('xm-dwmac.c')/CONFIG_XM_DWMAC', if_true: files('xm-dwmac.c')/" \
        "$QEMU_DIR/hw/net/meson.build"
    echo "  hw/net/meson.build: xm-dwmac.c now under XM_DWMAC"
fi
if ! grep -q xiongmai "$QEMU_DIR/hw/arm/meson.build"; then
    echo "arm_ss.add(when: 'CONFIG_XIONGMAI', if_true: files('xiongmai.c'))" \
        >> "$QEMU_DIR/hw/arm/meson.build"
    echo "  hw/arm/meson.build: added xiongmai.c"
fi

# Ambarella S3L (hw/arm/ambarella.c).  Same guarded appends as the others,
# for a fresh tree and an existing one alike.
if ! grep -q "^config AMBARELLA$" "$QEMU_DIR/hw/arm/Kconfig"; then
    cat >> "$QEMU_DIR/hw/arm/Kconfig" <<'KCONFIG'

config AMBARELLA
    bool
    default y
    depends on TCG && ARM
    select SERIAL_MM
    select UNIMP
    select A9MPCORE
    select PL310
    select I2C
    select SDHCI
    select XM_DWMAC
KCONFIG
    echo "  hw/arm/Kconfig: added AMBARELLA"
fi
for f in amb-vic amb-timer amb-rct amb-gpio amb-nand amb-dsp; do
    if ! grep -q "'$f.c'" "$QEMU_DIR/hw/misc/meson.build"; then
        echo "system_ss.add(when: 'CONFIG_AMBARELLA', if_true: files('$f.c'))" \
            >> "$QEMU_DIR/hw/misc/meson.build"
        echo "  hw/misc/meson.build: added $f.c"
    fi
done
# shared software encoders amb-dsp.c calls: the JPEG scan coder and the H.264
# slice/header coder, each already built for the XM/GM/Ingenic models too.  The
# file is guarded per machine (meson folds the duplicate adds into one build of
# it), so an Ambarella-only configuration links without CONFIG_XIONGMAI.
for b in jpeg-enc.c hantro-h264.c; do
    if ! grep -q "CONFIG_AMBARELLA', if_true: files('$b')" \
            "$QEMU_DIR/hw/misc/meson.build"; then
        echo "system_ss.add(when: 'CONFIG_AMBARELLA', if_true: files('$b'))" \
            >> "$QEMU_DIR/hw/misc/meson.build"
        echo "  hw/misc/meson.build: added $b for AMBARELLA"
    fi
done
if ! grep -q "'amb-idc.c'" "$QEMU_DIR/hw/i2c/meson.build"; then
    echo "system_ss.add(when: 'CONFIG_AMBARELLA', if_true: files('amb-idc.c'))" \
        >> "$QEMU_DIR/hw/i2c/meson.build"
    echo "  hw/i2c/meson.build: added amb-idc.c"
fi
if ! grep -q "'ambarella.c'" "$QEMU_DIR/hw/arm/meson.build"; then
    echo "arm_ss.add(when: 'CONFIG_AMBARELLA', if_true: files('ambarella.c'))" \
        >> "$QEMU_DIR/hw/arm/meson.build"
    echo "  hw/arm/meson.build: added ambarella.c"
fi

# Goke GK7101/GK7102: Goke's own Ambarella-IP design (hw/arm/goke.c), seen
# by its software through a register-scrambling HAL. Same guarded appends
# as Xiongmai, for a fresh tree and an existing one alike.
if ! grep -q "^config GOKE$" "$QEMU_DIR/hw/arm/Kconfig"; then
    cat >> "$QEMU_DIR/hw/arm/Kconfig" <<'KCONFIG'

config GOKE
    bool
    default y
    depends on TCG && ARM
    select SERIAL_MM
    select OR_IRQ
    select PTIMER
    select HISI_MISC
    select SDHCI
    select UNIMP
    select XM_DWMAC
    select I2C
    select HISI_I2C
KCONFIG
    echo "  hw/arm/Kconfig: added GOKE"
fi
for f in gk-vic gk-timer gk-wdt gk-sflash gk-ephy gk-remap gk-dma gk-dsp gk-crypto; do
    if ! grep -q "'$f.c'" "$QEMU_DIR/hw/misc/meson.build"; then
        echo "system_ss.add(when: 'CONFIG_GOKE', if_true: files('$f.c'))" \
            >> "$QEMU_DIR/hw/misc/meson.build"
        echo "  hw/misc/meson.build: added $f.c"
    fi
done
# the shared software encoders gk-dsp.c calls, guarded per machine as for
# Ambarella (meson folds the duplicate adds into one build of each)
for b in jpeg-enc.c hantro-h264.c; do
    if ! grep -q "CONFIG_GOKE', if_true: files('$b')" \
            "$QEMU_DIR/hw/misc/meson.build"; then
        echo "system_ss.add(when: 'CONFIG_GOKE', if_true: files('$b'))" \
            >> "$QEMU_DIR/hw/misc/meson.build"
        echo "  hw/misc/meson.build: added $b for GOKE"
    fi
done
if ! grep -q "'gk-idc.c'" "$QEMU_DIR/hw/i2c/meson.build"; then
    echo "system_ss.add(when: 'CONFIG_GOKE', if_true: files('gk-idc.c'))" \
        >> "$QEMU_DIR/hw/i2c/meson.build"
    echo "  hw/i2c/meson.build: added gk-idc.c"
fi
if ! grep -q "'goke.c'" "$QEMU_DIR/hw/arm/meson.build"; then
    echo "arm_ss.add(when: 'CONFIG_GOKE', if_true: files('goke.c'))" \
        >> "$QEMU_DIR/hw/arm/meson.build"
    echo "  hw/arm/meson.build: added goke.c"
fi

# Anyka AK39xx: ARM926 camera SoCs (hw/arm/anyka.c).  Same guarded
# appends as Goke, for a fresh tree and an existing one alike.
if ! grep -q "^config ANYKA$" "$QEMU_DIR/hw/arm/Kconfig"; then
    cat >> "$QEMU_DIR/hw/arm/Kconfig" <<'KCONFIG'

config ANYKA
    bool
    default y
    depends on TCG && ARM
    select PTIMER
    select HISI_MISC
    select UNIMP
    select SSI
    select I2C
    select XM_DWMAC
    select SD
    select USB
KCONFIG
    echo "  hw/arm/Kconfig: added ANYKA"
else
    for sym in I2C XM_DWMAC SD USB; do
        if ! sed -n '/^config ANYKA$/,/^$/p' "$QEMU_DIR/hw/arm/Kconfig" | \
                grep -q "select $sym\$"; then
            sed -i "/^config ANYKA\$/,/^\$/{/select SSI\$/a\\    select $sym
}" "$QEMU_DIR/hw/arm/Kconfig"
            echo "  hw/arm/Kconfig: ANYKA now selects $sym"
        fi
    done
fi
# ak-tick.c became part of ak-av130-intc.c (the AV130's timers and
# interrupt controller): a tree configured before drops its entry.
sed -i "/'ak-tick.c'/d" "$QEMU_DIR/hw/timer/meson.build"
rm -f "$QEMU_DIR/hw/timer/ak-tick.c"
for f in misc/ak-sysctrl misc/ak-av130-intc misc/ak-isp misc/ak-adda misc/ak-l2 misc/ak-ddrc char/ak-uart ssi/ak-spi ssi/ak-spinor ssi/ak-sfc gpio/ak-gpio usb/ak-usb usb/hcd-musb i2c/ak-i2c sd/ak-mci; do
    if ! grep -q "'${f#*/}.c'" "$QEMU_DIR/hw/${f%/*}/meson.build"; then
        echo "system_ss.add(when: 'CONFIG_ANYKA', if_true: files('${f#*/}.c'))" \
            >> "$QEMU_DIR/hw/${f%/*}/meson.build"
        echo "  hw/${f%/*}/meson.build: added ${f#*/}.c"
    fi
done
if ! grep -q "'anyka.c'" "$QEMU_DIR/hw/arm/meson.build"; then
    echo "arm_ss.add(when: 'CONFIG_ANYKA', if_true: files('anyka.c'))" \
        >> "$QEMU_DIR/hw/arm/meson.build"
    echo "  hw/arm/meson.build: added anyka.c"
fi
# EV200's Hantro 8290 (ak-h8290.c) and EV300's Allegro core (ingenic-avpu.c,
# the same IP as Ingenic's AVPU) code with the shared software encoders;
# guarded per machine as for Ambarella, so an Anyka-only configuration links
# without CONFIG_XIONGMAI or CONFIG_INGENIC.
for b in ak-h8290.c jpeg-enc.c hantro-h264.c ingenic-avpu.c hevc-enc.c; do
    if ! grep -q "CONFIG_ANYKA', if_true: files('$b')" \
            "$QEMU_DIR/hw/misc/meson.build"; then
        echo "system_ss.add(when: 'CONFIG_ANYKA', if_true: files('$b'))" \
            >> "$QEMU_DIR/hw/misc/meson.build"
        echo "  hw/misc/meson.build: added $b for ANYKA"
    fi
done

# SigmaStar (MStar) ARMv7: Cortex-A7 SoCs behind the RIU (hw/arm/sigmastar.c).
# Same guarded appends as Anyka, for a fresh tree and an existing one alike.
if ! grep -q "^config SIGMASTAR$" "$QEMU_DIR/hw/arm/Kconfig"; then
    cat >> "$QEMU_DIR/hw/arm/Kconfig" <<'KCONFIG'

config SIGMASTAR
    bool
    default y
    depends on TCG && ARM
    select A15MPCORE
    select DS1338
    select ARM_GIC
    select SERIAL_MM
    select UNIMP
    select USB_EHCI_SYSBUS
    select AHCI_SYSBUS
    select I2C
    select HISI_I2C
    select SD
KCONFIG
    echo "  hw/arm/Kconfig: added SIGMASTAR"
else
    for sym in A15MPCORE DS1338 ARM_GIC SERIAL_MM UNIMP USB_EHCI_SYSBUS AHCI_SYSBUS I2C HISI_I2C SD OR_IRQ; do
        if ! sed -n '/^config SIGMASTAR$/,/^$/p' "$QEMU_DIR/hw/arm/Kconfig" | \
                grep -q "select $sym\$"; then
            sed -i "/^config SIGMASTAR\$/,/^\$/{/depends on TCG \&\& ARM\$/a\\    select $sym
}" "$QEMU_DIR/hw/arm/Kconfig"
            echo "  hw/arm/Kconfig: SIGMASTAR now selects $sym"
        fi
    done
fi
for f in rtc/sstar-rtcpwc i2c/os04d10 misc/sstar-iford-scl misc/sstar-iford-isp misc/sstar-ifado-isp misc/sstar-ifado-ipu misc/sstar-sim-net misc/sstar-adclp misc/sstar-gop misc/sstar-riu misc/sstar-xzdec misc/sstar-crypto rtc/sstar-rtc misc/sstar-vip-gamma misc/sstar-i3-isp misc/sstar-i3-scl misc/sstar-mfe misc/sstar-mhe misc/sstar-i3-jpe misc/sstar-vhe misc/sstar-wave5 misc/sstar-ive misc/sstar-i6e-scl misc/sstar-i6e-divp misc/sstar-i6e-ipu misc/sstar-m6-media misc/sstar-isp misc/sstar-vif misc/sstar-jpe misc/sstar-bach misc/sstar-i3-bach gpio/sstar-i3-gpio gpio/sstar-gpio sd/sstar-fcie misc/sstar-cmdq i2c/sstar-i2c intc/sstar-intc timer/sstar-timer char/sstar-uart ssi/sstar-fsp ssi/sstar-mspi dma/sstar-bdma dma/sstar-movedma net/sstar-emac display/mstar-ge display/mstar-disp usb/sstar-uhc; do
    if ! grep -q "'${f#*/}.c'" "$QEMU_DIR/hw/${f%/*}/meson.build"; then
        echo "system_ss.add(when: 'CONFIG_SIGMASTAR', if_true: files('${f#*/}.c'))" \
            >> "$QEMU_DIR/hw/${f%/*}/meson.build"
        echo "  hw/${f%/*}/meson.build: added ${f#*/}.c"
    fi
done
# The VPU model decodes with libavcodec when it is there (pkg-config), and
# answers its registers without pictures when it is not (FFmpeg 4.0 or
# later, libavcodec 58: the send/receive API).  (The define
# reaches every system_ss file; only sstar-vpu.c looks at it.)
if ! grep -q "'sstar-vpu.c'" "$QEMU_DIR/hw/misc/meson.build"; then
    cat >> "$QEMU_DIR/hw/misc/meson.build" <<'MESON'
sstar_avcodec = dependency('libavcodec', version: '>=58', required: false)
sstar_avutil = dependency('libavutil', version: '>=56', required: false)
if sstar_avcodec.found() and sstar_avutil.found()
  system_ss.add(when: 'CONFIG_SIGMASTAR', if_true: [files('sstar-vpu.c'),
    sstar_avcodec, sstar_avutil,
    declare_dependency(compile_args: '-DSSTAR_VPU_LIBAVCODEC')])
else
  system_ss.add(when: 'CONFIG_SIGMASTAR', if_true: files('sstar-vpu.c'))
endif
MESON
    echo "  hw/misc/meson.build: added sstar-vpu.c"
fi
# ... and a tree configured before the FFmpeg version floor gets it
if grep -q "dependency('libavcodec', required: false)" \
        "$QEMU_DIR/hw/misc/meson.build"; then
    sed -i "s/dependency('libavcodec', required: false)/dependency('libavcodec', version: '>=58', required: false)/; s/dependency('libavutil', required: false)/dependency('libavutil', version: '>=56', required: false)/" \
        "$QEMU_DIR/hw/misc/meson.build"
    echo "  hw/misc/meson.build: FFmpeg 4.0 floor for sstar-vpu"
fi
# The encoder model encodes with libavcodec's libx264 and libx265 when
# they are there, and writes placeholder frames when they are not.  It
# comes after the VPU block, whose dependencies it shares.  A tree that
# built it unconditionally loses that line first.
if grep -q "^system_ss.add(when: 'CONFIG_SIGMASTAR', if_true: files('sstar-venc.c'))$" \
        "$QEMU_DIR/hw/misc/meson.build"; then
    sed -i "/^system_ss.add(when: 'CONFIG_SIGMASTAR', if_true: files('sstar-venc.c'))\$/d" \
        "$QEMU_DIR/hw/misc/meson.build"
fi
if ! grep -q "'sstar-venc.c'" "$QEMU_DIR/hw/misc/meson.build"; then
    cat >> "$QEMU_DIR/hw/misc/meson.build" <<'MESON'
if sstar_avcodec.found() and sstar_avutil.found()
  system_ss.add(when: 'CONFIG_SIGMASTAR', if_true: [files('sstar-venc.c'),
    sstar_avcodec, sstar_avutil,
    declare_dependency(compile_args: '-DSSTAR_VENC_LIBAVCODEC')])
else
  system_ss.add(when: 'CONFIG_SIGMASTAR', if_true: files('sstar-venc.c'))
endif
MESON
    echo "  hw/misc/meson.build: added sstar-venc.c"
fi
if ! grep -q "'sigmastar.c'" "$QEMU_DIR/hw/arm/meson.build"; then
    echo "arm_ss.add(when: 'CONFIG_SIGMASTAR', if_true: files('sigmastar.c'))" \
        >> "$QEMU_DIR/hw/arm/meson.build"
    echo "  hw/arm/meson.build: added sigmastar.c"
fi

# Novatek NT9856x (NA51089): Cortex-A9 camera SoCs (hw/arm/novatek.c).
# Same guarded appends as SigmaStar, for a fresh tree and an existing one
# alike.
if ! grep -q "^config NOVATEK$" "$QEMU_DIR/hw/arm/Kconfig"; then
    cat >> "$QEMU_DIR/hw/arm/Kconfig" <<'KCONFIG'

config NOVATEK
    bool
    default y
    depends on TCG && ARM
    select A9MPCORE
    select ARM_GIC
    select PL310
    select PTIMER
    select SERIAL_MM
    select UNIMP
    select HISI_MISC
    select SD
    select USB_EHCI_SYSBUS
    select HISI_I2C
    select AHCI_SYSBUS
    select SDHCI
    select AT24C
    select USB_XHCI_SYSBUS
    select SSI
    select DDC
    select BITBANG_I2C
    select DS1338
KCONFIG
    echo "  hw/arm/Kconfig: added NOVATEK"
else
    for sym in A9MPCORE ARM_GIC PL310 PTIMER SERIAL_MM UNIMP HISI_MISC SD USB_EHCI_SYSBUS HISI_I2C AHCI_SYSBUS SDHCI AT24C USB_XHCI_SYSBUS SSI DDC BITBANG_I2C DS1338; do
        if ! sed -n '/^config NOVATEK$/,/^$/p' "$QEMU_DIR/hw/arm/Kconfig" | \
                grep -q "select $sym\$"; then
            sed -i "/^config NOVATEK\$/,/^\$/{/depends on TCG \&\& ARM\$/a\\    select $sym
}" "$QEMU_DIR/hw/arm/Kconfig"
            echo "  hw/arm/Kconfig: NOVATEK now selects $sym"
        fi
    done
fi
for f in misc/nvt-top misc/nvt-cg misc/nvt-wdt misc/nvt-otp misc/nvt-rng misc/nvt-pwm misc/nvt-crypto misc/nvt-hash misc/nvt-rsa misc/nvt-media misc/nvt-pixel misc/nvt-gfx misc/nvt-ai misc/nvt-md misc/nvt-ive misc/nvt-audio misc/nvt-dai misc/nvt-engine misc/nvt-hdmi display/nvt-lcd300 display/nvt-lcd210 display/nvt-ide display/nvt-dsi timer/nvt-timer timer/nvt-fttmr010 timer/nvt-hrtimer gpio/nvt-ftgpio010 i2c/nvt-ftiic010 dma/nvt-ftdmac030 dma/nvt-ftdmac020 ssi/nvt-ftssp010 misc/nvt-na51068-misc misc/nvt-adc misc/nvt-ddrc misc/nvt-hwcopy misc/nvt-h26xdec-check misc/nvt-tse misc/nvt-arb misc/nvt-vcap316 misc/nvt-ir gpio/nvt-gpio rtc/nvt-rtc ssi/nvt-flash ssi/nvt-spi sd/nvt-sdio net/nvt-eqos usb/nvt-usb i2c/nvt-i2c misc/poe-pse misc/lt8619c misc/ds18b20 misc/at24c-blocks rtc/rsm4337; do
    if ! grep -q "'${f#*/}.c'" "$QEMU_DIR/hw/${f%/*}/meson.build"; then
        echo "system_ss.add(when: 'CONFIG_NOVATEK', if_true: files('${f#*/}.c'))" \
            >> "$QEMU_DIR/hw/${f%/*}/meson.build"
        echo "  hw/${f%/*}/meson.build: added ${f#*/}.c"
    fi
done
# The board chips Xiongmai's Novatek boards share with other families: the
# BM8563 (pcf8563) and ES8310 (es8311.c) of the RV11xx boards, built for
# NOVATEK as well (a source set takes a file once, whichever symbol adds it)
for f in rtc/rk-pcf8563 audio/rk-es8311; do
    if ! grep -q "CONFIG_NOVATEK', if_true: files('${f#*/}.c')" \
            "$QEMU_DIR/hw/${f%/*}/meson.build"; then
        echo "system_ss.add(when: 'CONFIG_NOVATEK', if_true: files('${f#*/}.c'))" \
            >> "$QEMU_DIR/hw/${f%/*}/meson.build"
        echo "  hw/${f%/*}/meson.build: ${f#*/}.c for NOVATEK too"
    fi
done
# NA51068's GM2D
if ! grep -q "'nvt-gm2d.c'" "$QEMU_DIR/hw/misc/meson.build"; then
    echo "system_ss.add(when: 'CONFIG_NOVATEK', if_true: files('nvt-gm2d.c'))" \
        >> "$QEMU_DIR/hw/misc/meson.build"
    echo "  hw/misc/meson.build: added nvt-gm2d.c"
fi
# The H.26x engine codes its pictures with x264 / x265 when pkg-config
# finds them, and writes filler slices when it does not (nvt-h26x.c).
# (The defines reach every system_ss file; only nvt-h26x.c looks.)
# Two meson features, auto by default: configure -Dx264=disabled builds
# without one even when it is installed, -Dx264=enabled insists on it.
if ! grep -q "^option('x264'" "$QEMU_DIR/meson_options.txt"; then
    cat >> "$QEMU_DIR/meson_options.txt" <<'MESON'
option('x264', type : 'feature', value : 'auto',
       description: 'libx264: Novatek H.264 encoder pictures (nvt-h26x)')
option('x265', type : 'feature', value : 'auto',
       description: 'libx265: Novatek H.265 encoder pictures (nvt-h26x)')
MESON
    echo "  meson_options.txt: added x264, x265"
fi
# A tree from before the options looks the libraries up unconditionally.
if grep -q "^nvt_x26\([45]\) = dependency('x26[45]', required: false)$" \
        "$QEMU_DIR/hw/misc/meson.build"; then
    sed -i "s/^nvt_x26\([45]\) = dependency('x26\([45]\)', required: false)$/nvt_x26\1 = dependency('x26\2', required: get_option('x26\2'))/" \
        "$QEMU_DIR/hw/misc/meson.build"
    echo "  hw/misc/meson.build: x264 / x265 follow their options"
fi
if ! grep -q "'nvt-h26x.c'" "$QEMU_DIR/hw/misc/meson.build"; then
    cat >> "$QEMU_DIR/hw/misc/meson.build" <<'MESON'
nvt_x264 = dependency('x264', required: get_option('x264'))
nvt_x265 = dependency('x265', required: get_option('x265'))
nvt_h26x = [files('nvt-h26x.c')]
if nvt_x264.found()
  nvt_h26x += [nvt_x264, declare_dependency(compile_args: '-DNVT_H26X_X264')]
endif
if nvt_x265.found()
  nvt_h26x += [nvt_x265, declare_dependency(compile_args: '-DNVT_H26X_X265')]
endif
system_ss.add(when: 'CONFIG_NOVATEK', if_true: nvt_h26x)
MESON
    echo "  hw/misc/meson.build: added nvt-h26x.c"
fi
if ! grep -q "'novatek.c'" "$QEMU_DIR/hw/arm/meson.build"; then
    echo "arm_ss.add(when: 'CONFIG_NOVATEK', if_true: files('novatek.c'))" \
        >> "$QEMU_DIR/hw/arm/meson.build"
    echo "  hw/arm/meson.build: added novatek.c"
fi
# The NA51103 decoder writes pictures when libavcodec is there (pkg-config),
# as sstar-vpu does, and completes its jobs without them when it is not.
# A tree that listed it plainly is upgraded.
if grep -q "^system_ss.add(when: 'CONFIG_NOVATEK', if_true: files('nvt-h26xdec.c'))$" \
        "$QEMU_DIR/hw/misc/meson.build"; then
    sed -i "/^system_ss.add(when: 'CONFIG_NOVATEK', if_true: files('nvt-h26xdec.c'))$/d" \
        "$QEMU_DIR/hw/misc/meson.build"
fi
# An earlier version of the step above also deleted the fallback below.
if grep -q "^nvt_avcodec = " "$QEMU_DIR/hw/misc/meson.build" &&
   ! grep -q "^  system_ss.add(when: 'CONFIG_NOVATEK', if_true: files('nvt-h26xdec.c'))$" \
        "$QEMU_DIR/hw/misc/meson.build"; then
    sed -i "/^if nvt_avcodec.found()/,/^endif$/ s/^else$/else\n  system_ss.add(when: 'CONFIG_NOVATEK', if_true: files('nvt-h26xdec.c'))/" \
        "$QEMU_DIR/hw/misc/meson.build"
    echo "  hw/misc/meson.build: restored nvt-h26xdec.c without libavcodec"
fi
if ! grep -q "'nvt-h26xdec.c'" "$QEMU_DIR/hw/misc/meson.build"; then
    cat >> "$QEMU_DIR/hw/misc/meson.build" <<'MESON'
nvt_avcodec = dependency('libavcodec', version: '>=58', required: false)
nvt_avutil = dependency('libavutil', version: '>=56', required: false)
if nvt_avcodec.found() and nvt_avutil.found()
  system_ss.add(when: 'CONFIG_NOVATEK', if_true: [files('nvt-h26xdec.c'),
    nvt_avcodec, nvt_avutil,
    declare_dependency(compile_args: '-DNVT_H26XDEC_LIBAVCODEC')])
else
  system_ss.add(when: 'CONFIG_NOVATEK', if_true: files('nvt-h26xdec.c'))
endif
MESON
    echo "  hw/misc/meson.build: added nvt-h26xdec.c"
fi
if ! grep -q "'nvt-gzip.c'" "$QEMU_DIR/hw/misc/meson.build"; then
    echo "system_ss.add(when: 'CONFIG_NOVATEK', if_true: [files('nvt-gzip.c'), zlib])" \
        >> "$QEMU_DIR/hw/misc/meson.build"
    echo "  hw/misc/meson.build: added nvt-gzip.c"
fi
if ! grep -q "'nvt-bootrom.c'" "$QEMU_DIR/hw/arm/meson.build"; then
    echo "arm_ss.add(when: 'CONFIG_NOVATEK', if_true: files('nvt-bootrom.c'))" \
        >> "$QEMU_DIR/hw/arm/meson.build"
    echo "  hw/arm/meson.build: added nvt-bootrom.c"
fi
if ! grep -q "'novatek-na51068.c'" "$QEMU_DIR/hw/arm/meson.build"; then
    echo "arm_ss.add(when: 'CONFIG_NOVATEK', if_true: files('novatek-na51068.c'))" \
        >> "$QEMU_DIR/hw/arm/meson.build"
    echo "  hw/arm/meson.build: added novatek-na51068.c"
fi
if ! grep -q "'nvt-lzma.c'" "$QEMU_DIR/hw/arm/meson.build"; then
    echo "arm_ss.add(when: 'CONFIG_NOVATEK', if_true: files('nvt-lzma.c'))" \
        >> "$QEMU_DIR/hw/arm/meson.build"
    echo "  hw/arm/meson.build: added nvt-lzma.c"
fi

# Axera AX620E family (AX630C/AX620Q): Cortex-A53 SoCs (hw/arm/axera.c).
# Ordinary ARM infrastructure (GIC-400, ARMv8 generic timer, a DW-APB
# UART) unlike the RIU/HAL-indirected families above; no satellite device
# files yet. Same guarded appends as SigmaStar/Novatek, for a fresh tree
# and an existing one alike.
if ! grep -q "^config AXERA$" "$QEMU_DIR/hw/arm/Kconfig"; then
    cat >> "$QEMU_DIR/hw/arm/Kconfig" <<'KCONFIG'

config AXERA
    bool
    default y
    depends on TCG && ARM
    select ARM_GIC
    select SERIAL_MM
    select UNIMP
    select HISI_MISC
    select CADENCE_SDHCI
    select USB_DWC3
    select SSI_M25P80
    select HISI_I2C
KCONFIG
    echo "  hw/arm/Kconfig: added AXERA"
else
    for sym in ARM_GIC SERIAL_MM UNIMP HISI_MISC CADENCE_SDHCI USB_DWC3 SSI_M25P80 HISI_I2C; do
        if ! sed -n '/^config AXERA$/,/^$/p' "$QEMU_DIR/hw/arm/Kconfig" | \
                grep -q "select $sym\$"; then
            sed -i "/^config AXERA\$/,/^\$/{/depends on TCG \&\& ARM\$/a\\    select $sym
}" "$QEMU_DIR/hw/arm/Kconfig"
            echo "  hw/arm/Kconfig: AXERA now selects $sym"
        fi
    done
fi
if ! grep -q "'axera.c'" "$QEMU_DIR/hw/arm/meson.build"; then
    echo "arm_ss.add(when: 'CONFIG_AXERA', if_true: files('axera.c'))" \
        >> "$QEMU_DIR/hw/arm/meson.build"
    echo "  hw/arm/meson.build: added axera.c"
fi
if ! grep -q "'axera-eip130.c'" "$QEMU_DIR/hw/misc/meson.build"; then
    echo "system_ss.add(when: 'CONFIG_AXERA', if_true: files('axera-eip130.c'))" \
        >> "$QEMU_DIR/hw/misc/meson.build"
    echo "  hw/misc/meson.build: added axera-eip130.c"
fi
# shared coders for axera-vcmd (VC8000E): H.264 slices, H.265 slices, JPEG
for b in hantro-h264.c hevc-enc.c jpeg-enc.c; do
    if ! grep -q "CONFIG_AXERA', if_true: files('$b')" \
            "$QEMU_DIR/hw/misc/meson.build"; then
        echo "system_ss.add(when: 'CONFIG_AXERA', if_true: files('$b'))" \
            >> "$QEMU_DIR/hw/misc/meson.build"
        echo "  hw/misc/meson.build: added $b for AXERA"
    fi
done
if ! grep -q "'axera-vcmd.c'" "$QEMU_DIR/hw/misc/meson.build"; then
    echo "system_ss.add(when: 'CONFIG_AXERA', if_true: files('axera-vcmd.c'))" \
        >> "$QEMU_DIR/hw/misc/meson.build"
    echo "  hw/misc/meson.build: added axera-vcmd.c"
fi
if ! grep -q "'axera-pllc.c'" "$QEMU_DIR/hw/misc/meson.build"; then
    echo "system_ss.add(when: 'CONFIG_AXERA', if_true: files('axera-pllc.c'))" \
        >> "$QEMU_DIR/hw/misc/meson.build"
    echo "  hw/misc/meson.build: added axera-pllc.c"
fi
if ! grep -q "'axera-dw-spi.c'" "$QEMU_DIR/hw/misc/meson.build"; then
    echo "system_ss.add(when: 'CONFIG_AXERA', if_true: files('axera-dw-spi.c'))" \
        >> "$QEMU_DIR/hw/misc/meson.build"
    echo "  hw/misc/meson.build: added axera-dw-spi.c"
fi
if ! grep -q "'axera-spi-nor.c'" "$QEMU_DIR/hw/misc/meson.build"; then
    echo "system_ss.add(when: 'CONFIG_AXERA', if_true: files('axera-spi-nor.c'))" \
        >> "$QEMU_DIR/hw/misc/meson.build"
    echo "  hw/misc/meson.build: added axera-spi-nor.c"
fi
if ! grep -q "'axera-bl1-timer.c'" "$QEMU_DIR/hw/misc/meson.build"; then
    echo "system_ss.add(when: 'CONFIG_AXERA', if_true: files('axera-bl1-timer.c'))" \
        >> "$QEMU_DIR/hw/misc/meson.build"
    echo "  hw/misc/meson.build: added axera-bl1-timer.c"
fi
if ! grep -q "'axera-ddr-pll.c'" "$QEMU_DIR/hw/misc/meson.build"; then
    echo "system_ss.add(when: 'CONFIG_AXERA', if_true: files('axera-ddr-pll.c'))" \
        >> "$QEMU_DIR/hw/misc/meson.build"
    echo "  hw/misc/meson.build: added axera-ddr-pll.c"
fi
if ! grep -q "'axera-ax620u-ddr-pll.c'" "$QEMU_DIR/hw/misc/meson.build"; then
    echo "system_ss.add(when: 'CONFIG_AXERA', if_true: files('axera-ax620u-ddr-pll.c'))" \
        >> "$QEMU_DIR/hw/misc/meson.build"
    echo "  hw/misc/meson.build: added axera-ax620u-ddr-pll.c"
fi
if ! grep -q "'axera-ax620u-smp-wake.c'" "$QEMU_DIR/hw/misc/meson.build"; then
    echo "system_ss.add(when: 'CONFIG_AXERA', if_true: files('axera-ax620u-smp-wake.c'))" \
        >> "$QEMU_DIR/hw/misc/meson.build"
    echo "  hw/misc/meson.build: added axera-ax620u-smp-wake.c"
fi
if ! grep -q "'axera-ax620u-clkrst.c'" "$QEMU_DIR/hw/misc/meson.build"; then
    echo "system_ss.add(when: 'CONFIG_AXERA', if_true: files('axera-ax620u-clkrst.c'))" \
        >> "$QEMU_DIR/hw/misc/meson.build"
    echo "  hw/misc/meson.build: added axera-ax620u-clkrst.c"
fi
if ! grep -q "'axera-spi-nand.c'" "$QEMU_DIR/hw/misc/meson.build"; then
    echo "system_ss.add(when: 'CONFIG_AXERA', if_true: files('axera-spi-nand.c'))" \
        >> "$QEMU_DIR/hw/misc/meson.build"
    echo "  hw/misc/meson.build: added axera-spi-nand.c"
fi
if ! grep -q "'axera-ddr-phy.c'" "$QEMU_DIR/hw/misc/meson.build"; then
    echo "system_ss.add(when: 'CONFIG_AXERA', if_true: files('axera-ddr-phy.c'))" \
        >> "$QEMU_DIR/hw/misc/meson.build"
    echo "  hw/misc/meson.build: added axera-ddr-phy.c"
fi
if ! grep -q "'axera-dmaper.c'" "$QEMU_DIR/hw/misc/meson.build"; then
    echo "system_ss.add(when: 'CONFIG_AXERA', if_true: files('axera-dmaper.c'))" \
        >> "$QEMU_DIR/hw/misc/meson.build"
    echo "  hw/misc/meson.build: added axera-dmaper.c"
fi
if ! grep -q "'axera-i2s.c'" "$QEMU_DIR/hw/misc/meson.build"; then
    echo "system_ss.add(when: 'CONFIG_AXERA', if_true: files('axera-i2s.c'))" \
        >> "$QEMU_DIR/hw/misc/meson.build"
    echo "  hw/misc/meson.build: added axera-i2s.c"
fi
if ! grep -q "'axera-dma-checksum.c'" "$QEMU_DIR/hw/misc/meson.build"; then
    echo "system_ss.add(when: 'CONFIG_AXERA', if_true: files('axera-dma-checksum.c'))" \
        >> "$QEMU_DIR/hw/misc/meson.build"
    echo "  hw/misc/meson.build: added axera-dma-checksum.c"
fi
if ! grep -q "'axera-gzipd.c'" "$QEMU_DIR/hw/misc/meson.build"; then
    echo "system_ss.add(when: 'CONFIG_AXERA', if_true: files('axera-gzipd.c'))" \
        >> "$QEMU_DIR/hw/misc/meson.build"
    echo "  hw/misc/meson.build: added axera-gzipd.c"
fi
if ! grep -q "'axera-axi-dmac.c'" "$QEMU_DIR/hw/misc/meson.build"; then
    echo "system_ss.add(when: 'CONFIG_AXERA', if_true: files('axera-axi-dmac.c'))" \
        >> "$QEMU_DIR/hw/misc/meson.build"
    echo "  hw/misc/meson.build: added axera-axi-dmac.c"
fi
if ! grep -q "'axera-wdt.c'" "$QEMU_DIR/hw/misc/meson.build"; then
    echo "system_ss.add(when: 'CONFIG_AXERA', if_true: files('axera-wdt.c'))" \
        >> "$QEMU_DIR/hw/misc/meson.build"
    echo "  hw/misc/meson.build: added axera-wdt.c"
fi
if ! grep -q "'axera-vin.c'" "$QEMU_DIR/hw/misc/meson.build"; then
    echo "system_ss.add(when: 'CONFIG_AXERA', if_true: files('axera-vin.c'))" \
        >> "$QEMU_DIR/hw/misc/meson.build"
    echo "  hw/misc/meson.build: added axera-vin.c"
fi
if ! grep -q "'axera-ivps-engine.c'" "$QEMU_DIR/hw/misc/meson.build"; then
    echo "system_ss.add(when: 'CONFIG_AXERA', if_true: files('axera-ivps-engine.c'))" \
        >> "$QEMU_DIR/hw/misc/meson.build"
    echo "  hw/misc/meson.build: added axera-ivps-engine.c"
fi
if ! grep -q "'axera-fbuf.c'" "$QEMU_DIR/hw/misc/meson.build"; then
    echo "system_ss.add(when: 'CONFIG_AXERA', if_true: files('axera-fbuf.c'))" \
        >> "$QEMU_DIR/hw/misc/meson.build"
    echo "  hw/misc/meson.build: added axera-fbuf.c"
fi
if ! grep -q "'axera-npu.c'" "$QEMU_DIR/hw/misc/meson.build"; then
    echo "system_ss.add(when: 'CONFIG_AXERA', if_true: files('axera-npu.c'))" \
        >> "$QEMU_DIR/hw/misc/meson.build"
    echo "  hw/misc/meson.build: added axera-npu.c"
fi
if ! grep -q "'axera-eqos.c'" "$QEMU_DIR/hw/net/meson.build"; then
    echo "system_ss.add(when: 'CONFIG_AXERA', if_true: files('axera-eqos.c'))" \
        >> "$QEMU_DIR/hw/net/meson.build"
    echo "  hw/net/meson.build: added axera-eqos.c"
fi
if ! grep -q "'axera-rtc.c'" "$QEMU_DIR/hw/rtc/meson.build"; then
    echo "system_ss.add(when: 'CONFIG_AXERA', if_true: files('axera-rtc.c'))" \
        >> "$QEMU_DIR/hw/rtc/meson.build"
    echo "  hw/rtc/meson.build: added axera-rtc.c"
fi

# hw/misc/Kconfig
if ! grep -q HISI_MISC "$QEMU_DIR/hw/misc/Kconfig"; then
    cat >> "$QEMU_DIR/hw/misc/Kconfig" <<'KCONFIG'

config HISI_MISC
    bool
KCONFIG
    echo "  patched hw/misc/Kconfig"
else
    echo "  hw/misc/Kconfig already patched"
fi

# NA51068's JPEG decode (nvt-media "jpg68") on the shared jpeg-dec.c
if ! grep -q "CONFIG_NOVATEK', if_true: files('jpeg-dec.c')" \
        "$QEMU_DIR/hw/misc/meson.build"; then
    echo "system_ss.add(when: 'CONFIG_NOVATEK', if_true: files('jpeg-dec.c'))" \
        >> "$QEMU_DIR/hw/misc/meson.build"
    echo "  hw/misc/meson.build: added jpeg-dec.c for NOVATEK"
fi

# shared coders for hisi-vedu: H.264 slices (H.265 slices, JPEG scans);
# hisi-aiao, the V4 audio DMA; xm-aiao, XM's (GK7206V11A)
# lotus-rtc/lotus-wdt, GK7206 (xmorca) RTC and 3-core SP805 watchdog block;
# hisi-pwm, the PWM controller every HiSilicon IPC part carries;
# hisi-vou / hisi-hdmitx, the Hi3536CV100 / DV100 and Hi3520DV200 display
# and HDMI TX; hisi-jpgd, their JPEG decoder, on the shared jpeg-dec.c;
# hisi-tde, the Hi3536CV100's node-list 2D engine (and the Hi3520 V100's);
# hisi-vou-v100 / hisi-viu-v100, the Hi3520 V100's display and capture
for b in hantro-h264.c hevc-enc.c jpeg-enc.c hisi-aiao.c xm-aiao.c lotus-rtc.c lotus-wdt.c hisi-pwm.c hisi-vou.c hisi-hdmitx.c hisi-jpgd.c jpeg-dec.c hisi-tde.c hisi-vou-v100.c hisi-viu-v100.c; do
    if ! grep -q "CONFIG_HISI_MISC', if_true: files('$b')" \
            "$QEMU_DIR/hw/misc/meson.build"; then
        echo "system_ss.add(when: 'CONFIG_HISI_MISC', if_true: files('$b'))" \
            >> "$QEMU_DIR/hw/misc/meson.build"
        echo "  hw/misc/meson.build: added $b for HISI_MISC"
    fi
done

# tlv320aic31, the TI codec on the NVR boards' I2C (hisilicon.c codec=):
# one line, the same for a fresh tree and an existing one
if ! grep -q "'tlv320aic31.c'" "$QEMU_DIR/hw/audio/meson.build"; then
    echo "system_ss.add(when: ['CONFIG_HISI_MISC', 'CONFIG_I2C'], if_true: files('tlv320aic31.c'))" \
        >> "$QEMU_DIR/hw/audio/meson.build"
    echo "  hw/audio/meson.build: added tlv320aic31.c for HISI_MISC with I2C"
fi
# nau88c10, the Nuvoton codec on Dahua's Hi3536C NVR boards (codec=)
if ! grep -q "'nau88c10.c'" "$QEMU_DIR/hw/audio/meson.build"; then
    echo "system_ss.add(when: ['CONFIG_HISI_MISC', 'CONFIG_I2C'], if_true: files('nau88c10.c'))" \
        >> "$QEMU_DIR/hw/audio/meson.build"
    echo "  hw/audio/meson.build: added nau88c10.c for HISI_MISC with I2C"
fi

# hisi-vdec, the Hi3536DV100 VDH / SCD: pictures decode with libavcodec when
# pkg-config finds it, and complete with nothing written when it does not
if ! grep -q "'hisi-vdec.c'" "$QEMU_DIR/hw/misc/meson.build"; then
    cat >> "$QEMU_DIR/hw/misc/meson.build" <<'MESON'
hisi_vdec_avcodec = dependency('libavcodec', version: '>=58', required: false)
hisi_vdec_avutil = dependency('libavutil', version: '>=56', required: false)
if hisi_vdec_avcodec.found() and hisi_vdec_avutil.found()
  system_ss.add(when: 'CONFIG_HISI_MISC', if_true: [files('hisi-vdec.c'),
    hisi_vdec_avcodec, hisi_vdec_avutil,
    declare_dependency(compile_args: '-DHISI_VDEC_LIBAVCODEC')])
else
  system_ss.add(when: 'CONFIG_HISI_MISC', if_true: files('hisi-vdec.c'))
endif
MESON
    echo "  hw/misc/meson.build: added hisi-vdec.c"
fi

# hw/misc/meson.build
if ! grep -q hisi-sysctl "$QEMU_DIR/hw/misc/meson.build"; then
    echo "system_ss.add(when: 'CONFIG_HISI_MISC', if_true: files('hisi-sysctl.c', 'hisi-crg.c', 'hisi-fmc.c', 'hisi-sfc350.c', 'hisi-himci.c', 'hisi-regbank.c', 'hisi-vedu.c', 'hisi-mipi-rx.c', 'hisi-rtc.c', 'hisi-ive.c', 'hisi-nnie.c', 'hisi-fastboot.c', 'hisi-gzip.c', 'hisi-hwrng.c', 'hisi-l2cache.c', 'hisi-xmsp804.c', 'hisi-ddrc-v1.c', 'hisi-vpss.c', 'hisi-vi.c', 'hisi-scene.c', 'hisi-ive-npu.c', 'hisi-ive-ops.c', 'lotus-vi.c', 'lotus-vpss.c', 'lotus-vgs.c', 'hisi-vgs.c', 'hisi-cipher.c', 'hisi-viu.c', 'hisi-vpss-v2.c', 'hisi-ipcm.c'))" \
        >> "$QEMU_DIR/hw/misc/meson.build"
    echo "  patched hw/misc/meson.build"
else
    if ! grep -q hisi-hwrng "$QEMU_DIR/hw/misc/meson.build"; then
        sed -i "s/'hisi-gzip.c'/'hisi-gzip.c', 'hisi-hwrng.c'/" \
            "$QEMU_DIR/hw/misc/meson.build"
        echo "  hw/misc/meson.build: added hisi-hwrng.c"
    fi
    if grep -q hisi-vi-fp "$QEMU_DIR/hw/misc/meson.build"; then
        # hisi-vi-fp (forged VI/VPSS/VEDU interrupts) gave way to hisi-vi
        # and hisi-vpss
        sed -i "s/, 'hisi-vi-fp.c'//" "$QEMU_DIR/hw/misc/meson.build"
        echo "  hw/misc/meson.build: removed hisi-vi-fp.c"
    fi
    if ! grep -q hisi-l2cache "$QEMU_DIR/hw/misc/meson.build"; then
        sed -i "s/'hisi-hwrng.c'/'hisi-hwrng.c', 'hisi-l2cache.c'/" \
            "$QEMU_DIR/hw/misc/meson.build"
        echo "  hw/misc/meson.build: added hisi-l2cache.c"
    fi
    if ! grep -q hisi-nnie "$QEMU_DIR/hw/misc/meson.build"; then
        sed -i "s/'hisi-ive.c'/'hisi-ive.c', 'hisi-nnie.c'/" \
            "$QEMU_DIR/hw/misc/meson.build"
        echo "  hw/misc/meson.build: added hisi-nnie.c"
    fi
    if ! grep -q hisi-xmsp804 "$QEMU_DIR/hw/misc/meson.build"; then
        sed -i "s/'hisi-l2cache.c'/'hisi-l2cache.c', 'hisi-xmsp804.c'/" \
            "$QEMU_DIR/hw/misc/meson.build"
        echo "  hw/misc/meson.build: added hisi-xmsp804.c"
    fi
    if ! grep -q hisi-ddrc-v1 "$QEMU_DIR/hw/misc/meson.build"; then
        sed -i "s/'hisi-xmsp804.c'/'hisi-xmsp804.c', 'hisi-ddrc-v1.c'/" \
            "$QEMU_DIR/hw/misc/meson.build"
        echo "  hw/misc/meson.build: added hisi-ddrc-v1.c"
    fi
    if ! grep -q hisi-vpss "$QEMU_DIR/hw/misc/meson.build"; then
        sed -i "s/'hisi-ddrc-v1.c'/'hisi-ddrc-v1.c', 'hisi-vpss.c'/" \
            "$QEMU_DIR/hw/misc/meson.build"
        echo "  hw/misc/meson.build: added hisi-vpss.c"
    fi
    if ! grep -q "'hisi-vi.c'" "$QEMU_DIR/hw/misc/meson.build"; then
        sed -i "s/'hisi-vpss.c'/'hisi-vpss.c', 'hisi-vi.c'/" \
            "$QEMU_DIR/hw/misc/meson.build"
        echo "  hw/misc/meson.build: added hisi-vi.c"
    fi
    if ! grep -q "'hisi-scene.c'" "$QEMU_DIR/hw/misc/meson.build"; then
        sed -i "s/'hisi-vi.c'/'hisi-vi.c', 'hisi-scene.c'/" \
            "$QEMU_DIR/hw/misc/meson.build"
        echo "  hw/misc/meson.build: added hisi-scene.c"
    fi
    if ! grep -q "'hisi-ive-npu.c'" "$QEMU_DIR/hw/misc/meson.build"; then
        sed -i "s/'hisi-scene.c'/'hisi-scene.c', 'hisi-ive-npu.c'/" \
            "$QEMU_DIR/hw/misc/meson.build"
        echo "  hw/misc/meson.build: added hisi-ive-npu.c"
    fi
    if ! grep -q "'hisi-ive-ops.c'" "$QEMU_DIR/hw/misc/meson.build"; then
        sed -i "s/'hisi-ive-npu.c'/'hisi-ive-npu.c', 'hisi-ive-ops.c'/" \
            "$QEMU_DIR/hw/misc/meson.build"
        echo "  hw/misc/meson.build: added hisi-ive-ops.c"
    fi
    if ! grep -q "'lotus-vi.c'" "$QEMU_DIR/hw/misc/meson.build"; then
        sed -i "s/'hisi-ive-ops.c'/'hisi-ive-ops.c', 'lotus-vi.c', 'lotus-vpss.c', 'lotus-vgs.c'/" \
            "$QEMU_DIR/hw/misc/meson.build"
        echo "  hw/misc/meson.build: added lotus-vi.c, lotus-vpss.c, lotus-vgs.c"
    fi
    if ! grep -q "'hisi-vgs.c'" "$QEMU_DIR/hw/misc/meson.build"; then
        sed -i "s/'lotus-vgs.c'/'lotus-vgs.c', 'hisi-vgs.c'/" \
            "$QEMU_DIR/hw/misc/meson.build"
        echo "  hw/misc/meson.build: added hisi-vgs.c"
    fi
    if ! grep -q "'hisi-cipher.c'" "$QEMU_DIR/hw/misc/meson.build"; then
        sed -i "s/'hisi-vgs.c'/'hisi-vgs.c', 'hisi-cipher.c'/" \
            "$QEMU_DIR/hw/misc/meson.build"
        echo "  hw/misc/meson.build: added hisi-cipher.c"
    fi
    if ! grep -q "'hisi-viu.c'" "$QEMU_DIR/hw/misc/meson.build"; then
        sed -i "s/'hisi-cipher.c'/'hisi-cipher.c', 'hisi-viu.c'/" \
            "$QEMU_DIR/hw/misc/meson.build"
        echo "  hw/misc/meson.build: added hisi-viu.c"
    fi
    if ! grep -q "'hisi-vpss-v2.c'" "$QEMU_DIR/hw/misc/meson.build"; then
        sed -i "s/'hisi-viu.c'/'hisi-viu.c', 'hisi-vpss-v2.c'/" \
            "$QEMU_DIR/hw/misc/meson.build"
        echo "  hw/misc/meson.build: added hisi-vpss-v2.c"
    fi
    if ! grep -q "'hisi-ipcm.c'" "$QEMU_DIR/hw/misc/meson.build"; then
        sed -i "s/'hisi-vpss-v2.c'/'hisi-vpss-v2.c', 'hisi-ipcm.c'/" \
            "$QEMU_DIR/hw/misc/meson.build"
        echo "  hw/misc/meson.build: added hisi-ipcm.c"
    fi
fi

# hw/net/Kconfig
if ! grep -q HISI_FEMAC "$QEMU_DIR/hw/net/Kconfig"; then
    cat >> "$QEMU_DIR/hw/net/Kconfig" <<'KCONFIG'

config HISI_FEMAC
    bool

config HISI_GMAC
    bool

config HISI_HIETH_SF
    bool
KCONFIG
    echo "  patched hw/net/Kconfig"
else
    if ! grep -q "config HISI_GMAC" "$QEMU_DIR/hw/net/Kconfig"; then
        cat >> "$QEMU_DIR/hw/net/Kconfig" <<'KCONFIG'

config HISI_GMAC
    bool
KCONFIG
        echo "  hw/net/Kconfig: added HISI_GMAC"
    fi
    if ! grep -q "config HISI_HIETH_SF" "$QEMU_DIR/hw/net/Kconfig"; then
        cat >> "$QEMU_DIR/hw/net/Kconfig" <<'KCONFIG'

config HISI_HIETH_SF
    bool
KCONFIG
        echo "  hw/net/Kconfig: added HISI_HIETH_SF"
    fi
fi

# hw/net/meson.build
if ! grep -q hisi-femac "$QEMU_DIR/hw/net/meson.build"; then
    echo "system_ss.add(when: 'CONFIG_HISI_FEMAC', if_true: files('hisi-femac.c'))" \
        >> "$QEMU_DIR/hw/net/meson.build"
    echo "  patched hw/net/meson.build (femac)"
else
    echo "  hw/net/meson.build already has femac"
fi
if ! grep -q hisi-gmac "$QEMU_DIR/hw/net/meson.build"; then
    echo "system_ss.add(when: 'CONFIG_HISI_GMAC', if_true: files('hisi-gmac.c'))" \
        >> "$QEMU_DIR/hw/net/meson.build"
    echo "  patched hw/net/meson.build (gmac)"
else
    echo "  hw/net/meson.build already has gmac"
fi
# the Hi3520 V100's H2GMAC, with the HiSilicon GMAC symbol
if ! grep -q "'hisi-h2gmac.c'" "$QEMU_DIR/hw/net/meson.build"; then
    echo "system_ss.add(when: 'CONFIG_HISI_GMAC', if_true: files('hisi-h2gmac.c'))" \
        >> "$QEMU_DIR/hw/net/meson.build"
    echo "  patched hw/net/meson.build (h2gmac)"
fi
# Faraday FTGMAC030 (GK7206 xmorca) — built with the HiSilicon FEMAC symbol
if ! grep -q ftgmac030 "$QEMU_DIR/hw/net/meson.build"; then
    echo "system_ss.add(when: 'CONFIG_HISI_FEMAC', if_true: files('ftgmac030.c'))" \
        >> "$QEMU_DIR/hw/net/meson.build"
    echo "  patched hw/net/meson.build (ftgmac030)"
fi
if ! grep -q hisi-hieth-sf "$QEMU_DIR/hw/net/meson.build"; then
    echo "system_ss.add(when: 'CONFIG_HISI_HIETH_SF', if_true: files('hisi-hieth-sf.c'))" \
        >> "$QEMU_DIR/hw/net/meson.build"
    echo "  patched hw/net/meson.build (hieth-sf)"
else
    echo "  hw/net/meson.build already has hieth-sf"
fi

# hw/i2c/Kconfig
if ! grep -q HISI_I2C "$QEMU_DIR/hw/i2c/Kconfig"; then
    cat >> "$QEMU_DIR/hw/i2c/Kconfig" <<'KCONFIG'

config HISI_I2C
    bool
    select I2C
KCONFIG
    echo "  patched hw/i2c/Kconfig"
else
    echo "  hw/i2c/Kconfig already patched"
fi

# hw/i2c/meson.build
if ! grep -q hisi-i2c "$QEMU_DIR/hw/i2c/meson.build"; then
    echo "system_ss.add(when: 'CONFIG_HISI_I2C', if_true: files('hisi-i2c.c', 'hisi-i2c-v1.c', 'hisi-i2c-dw.c', 'dw-i2c.c', 'hisi-imx335.c', 'hisi-imx307.c', 'hisi-imx291.c', 'hisi-imx385.c', 'hisi-imx415.c', 'hisi-f37.c', 'hisi-gc2053.c', 'hisi-sp2305.c', 'hisi-mis2006.c', 'hisi-nvp6124b.c', 'hisi-smartsens.c', 'axera-ov-sensor.c', 'axera-pcal6416a.c'))" \
        >> "$QEMU_DIR/hw/i2c/meson.build"
    echo "  patched hw/i2c/meson.build"
else
    # Existing tree — splice in any new files that aren't already listed.
    if ! grep -q hisi-i2c-v1 "$QEMU_DIR/hw/i2c/meson.build"; then
        sed -i "s/'hisi-i2c.c', 'hisi-imx335.c'/'hisi-i2c.c', 'hisi-i2c-v1.c', 'hisi-imx335.c'/" \
            "$QEMU_DIR/hw/i2c/meson.build"
        echo "  hw/i2c/meson.build: added hisi-i2c-v1.c"
    fi
    if ! grep -q hisi-i2c-dw "$QEMU_DIR/hw/i2c/meson.build"; then
        sed -i "s/'hisi-i2c-v1.c', 'hisi-imx335.c'/'hisi-i2c-v1.c', 'hisi-i2c-dw.c', 'hisi-imx335.c'/" \
            "$QEMU_DIR/hw/i2c/meson.build"
        echo "  hw/i2c/meson.build: added hisi-i2c-dw.c"
    fi
    if ! grep -q "'dw-i2c.c'" "$QEMU_DIR/hw/i2c/meson.build"; then
        sed -i "s/'hisi-i2c-dw.c', 'hisi-imx335.c'/'hisi-i2c-dw.c', 'dw-i2c.c', 'hisi-imx335.c'/" \
            "$QEMU_DIR/hw/i2c/meson.build"
        echo "  hw/i2c/meson.build: added dw-i2c.c"
    fi
    if ! grep -q hisi-imx291 "$QEMU_DIR/hw/i2c/meson.build"; then
        sed -i "s/'hisi-imx307.c'/'hisi-imx307.c', 'hisi-imx291.c'/" \
            "$QEMU_DIR/hw/i2c/meson.build"
        echo "  hw/i2c/meson.build: added hisi-imx291.c"
    fi
    if ! grep -q hisi-imx385 "$QEMU_DIR/hw/i2c/meson.build"; then
        sed -i "s/'hisi-imx291.c'/'hisi-imx291.c', 'hisi-imx385.c'/" \
            "$QEMU_DIR/hw/i2c/meson.build"
        echo "  hw/i2c/meson.build: added hisi-imx385.c"
    fi
    if ! grep -q hisi-imx415 "$QEMU_DIR/hw/i2c/meson.build"; then
        sed -i "s/'hisi-imx385.c'/'hisi-imx385.c', 'hisi-imx415.c'/" \
            "$QEMU_DIR/hw/i2c/meson.build"
        echo "  hw/i2c/meson.build: added hisi-imx415.c"
    fi
    if ! grep -q hisi-nvp6124b "$QEMU_DIR/hw/i2c/meson.build"; then
        sed -i "s/'hisi-mis2006.c'/'hisi-mis2006.c', 'hisi-nvp6124b.c'/" \
            "$QEMU_DIR/hw/i2c/meson.build"
        echo "  hw/i2c/meson.build: added hisi-nvp6124b.c"
    fi
    if ! grep -q "'axera-ov-sensor.c'" "$QEMU_DIR/hw/i2c/meson.build"; then
        sed -i "s/'hisi-smartsens.c'/'hisi-smartsens.c', 'axera-ov-sensor.c'/" \
            "$QEMU_DIR/hw/i2c/meson.build"
        echo "  hw/i2c/meson.build: added axera-ov-sensor.c"
    fi
    if ! grep -q "'axera-pcal6416a.c'" "$QEMU_DIR/hw/i2c/meson.build"; then
        sed -i "s/'axera-ov-sensor.c'/'axera-ov-sensor.c', 'axera-pcal6416a.c'/" \
            "$QEMU_DIR/hw/i2c/meson.build"
        echo "  hw/i2c/meson.build: added axera-pcal6416a.c"
    fi
    echo "system_ss.add(when: 'CONFIG_HISI_I2C', if_true: files('hisi-i2c.c', 'hisi-i2c-v1.c', 'hisi-i2c-dw.c'))" \
        >> "$QEMU_DIR/hw/i2c/meson.build"
    echo "  patched hw/i2c/meson.build"
fi
# The image sensors: any machine attaches any of them by name
# (hw/i2c/image-sensor.c), so every target builds them all.  A tree from
# before this has them in the families' lists: take them out of those.
sed -i -E "/CONFIG_(HISI_I2C|FULLHAN|GRAINMEDIA|INGENIC)/s/'(hisi-(imx[0-9]+|f37|gc2053|sp2305|mis2006|nvp6124b|smartsens)|galaxycore|ingenic-ov2735)\.c'(, )?//g" \
    "$QEMU_DIR/hw/i2c/meson.build"
if ! grep -q "'image-sensor.c'" "$QEMU_DIR/hw/i2c/meson.build"; then
    echo "system_ss.add(when: 'CONFIG_I2C', if_true: files('image-sensor.c', 'sensor-sync.c', 'neowine-alpu.c', 'nextchip-nvp1104.c', 'hisi-gpio-i2c.c', 'imx323.c', 'galaxycore.c', 'ov2710.c', 'imx577.c', 'imagedesign-mis.c', 'hisi-f37.c', 'hisi-imx291.c', 'hisi-imx307.c', 'hisi-imx335.c', 'hisi-imx385.c', 'hisi-imx415.c', 'hisi-mis2006.c', 'hisi-nvp6124b.c', 'hisi-smartsens.c', 'hisi-sp2305.c', 'ingenic-ov2735.c'))" \
        >> "$QEMU_DIR/hw/i2c/meson.build"
    echo "  hw/i2c/meson.build: added the image sensors"
fi
if ! grep -q hisi-imx585 "$QEMU_DIR/hw/i2c/meson.build"; then
    echo "system_ss.add(when: 'CONFIG_I2C', if_true: files('hisi-imx585.c'))" \
        >> "$QEMU_DIR/hw/i2c/meson.build"
fi
# The MS32006 stepper driver: Ingenic's motor= and Novatek's ptz= attach
# the one model.  A tree from before that has ingenic-ms32006.c instead.
sed -i "/'ingenic-ms32006.c'/d" "$QEMU_DIR/hw/i2c/meson.build"
rm -f "$QEMU_DIR/hw/i2c/ingenic-ms32006.c"
if ! grep -q "'ms32006.c'" "$QEMU_DIR/hw/i2c/meson.build"; then
    echo "system_ss.add(when: 'CONFIG_I2C', if_true: files('ms32006.c'))" \
        >> "$QEMU_DIR/hw/i2c/meson.build"
    echo "  hw/i2c/meson.build: added ms32006.c"
fi
# The AN41908A-family lens driver: any machine with an SSI bus may attach it.
if ! grep -q "'an41908.c'" "$QEMU_DIR/hw/ssi/meson.build"; then
    echo "system_ss.add(when: 'CONFIG_SSI', if_true: files('an41908.c'))" \
        >> "$QEMU_DIR/hw/ssi/meson.build"
    echo "  hw/ssi/meson.build: added an41908.c"
fi
if ! grep -q "'sensor-sync.c'" "$QEMU_DIR/hw/i2c/meson.build"; then
    sed -i "s/'image-sensor.c', /'image-sensor.c', 'sensor-sync.c', /" \
        "$QEMU_DIR/hw/i2c/meson.build"
    echo "  hw/i2c/meson.build: added sensor-sync.c"
fi
if ! grep -q "'neowine-alpu.c'" "$QEMU_DIR/hw/i2c/meson.build"; then
    sed -i "s/'image-sensor.c', /'image-sensor.c', 'neowine-alpu.c', /" \
        "$QEMU_DIR/hw/i2c/meson.build"
    echo "  hw/i2c/meson.build: added neowine-alpu.c"
fi
if ! grep -q "'nextchip-nvp1104.c'" "$QEMU_DIR/hw/i2c/meson.build"; then
    sed -i "s/'image-sensor.c', /'image-sensor.c', 'nextchip-nvp1104.c', /" \
        "$QEMU_DIR/hw/i2c/meson.build"
    echo "  hw/i2c/meson.build: added nextchip-nvp1104.c"
fi
if ! grep -q "'hisi-gpio-i2c.c'" "$QEMU_DIR/hw/i2c/meson.build"; then
    sed -i "s/'image-sensor.c', /'image-sensor.c', 'hisi-gpio-i2c.c', /" \
        "$QEMU_DIR/hw/i2c/meson.build"
    echo "  hw/i2c/meson.build: added hisi-gpio-i2c.c"
fi
if ! grep -q "'hisi-mcu.c'" "$QEMU_DIR/chardev/meson.build"; then
    sed -i "s/'msmouse.c',/'msmouse.c',\n    'hisi-mcu.c',/" \
        "$QEMU_DIR/chardev/meson.build"
    echo "  chardev/meson.build: added hisi-mcu.c"
fi
if ! grep -q "'imagedesign-mis.c'" "$QEMU_DIR/hw/i2c/meson.build"; then
    sed -i "s/'galaxycore.c', /'galaxycore.c', 'imagedesign-mis.c', /" \
        "$QEMU_DIR/hw/i2c/meson.build"
    echo "  hw/i2c/meson.build: added imagedesign-mis.c"
fi
if ! grep -q "'ov2710.c'" "$QEMU_DIR/hw/i2c/meson.build"; then
    sed -i "s/'galaxycore.c', /'galaxycore.c', 'ov2710.c', /" \
        "$QEMU_DIR/hw/i2c/meson.build"
    echo "  hw/i2c/meson.build: added ov2710.c"
fi
if ! grep -q "'imx577.c'" "$QEMU_DIR/hw/i2c/meson.build"; then
    sed -i "s/'ov2710.c', /'ov2710.c', 'imx577.c', /" \
        "$QEMU_DIR/hw/i2c/meson.build"
    echo "  hw/i2c/meson.build: added imx577.c"
fi
if ! grep -q "'ov9715.c'" "$QEMU_DIR/hw/i2c/meson.build"; then
    sed -i "s/'ov2710.c', /'ov2710.c', 'ov9715.c', /" \
        "$QEMU_DIR/hw/i2c/meson.build"
    echo "  hw/i2c/meson.build: added ov9715.c"
fi

# hw/ssi/Kconfig
if ! grep -q HISI_SPI "$QEMU_DIR/hw/ssi/Kconfig"; then
    cat >> "$QEMU_DIR/hw/ssi/Kconfig" <<'KCONFIG'

config HISI_SPI
    bool
    select SSI
KCONFIG
    echo "  patched hw/ssi/Kconfig"
else
    echo "  hw/ssi/Kconfig already patched"
fi

# hw/ssi/meson.build
if ! grep -q hisi-spi "$QEMU_DIR/hw/ssi/meson.build"; then
    echo "system_ss.add(when: 'CONFIG_HISI_SPI', if_true: files('hisi-spi.c', 'hisi-imx122.c'))" \
        >> "$QEMU_DIR/hw/ssi/meson.build"
    echo "  patched hw/ssi/meson.build"
else
    echo "  hw/ssi/meson.build already patched"
fi

# Allwinner V831/V833 (sun8iw19): Cortex-A7 camera SoCs
# (hw/arm/allwinner-v83x.c).  Same guarded appends as Anyka.  Its own
# devices are the hw/*/aw-*.c files, each built under ALLWINNER_V83X.
if ! grep -q "^config ALLWINNER_V83X$" "$QEMU_DIR/hw/arm/Kconfig"; then
    cat >> "$QEMU_DIR/hw/arm/Kconfig" <<'KCONFIG'

config ALLWINNER_V83X
    bool
    default y
    depends on TCG && ARM
    select ARM_GIC
    select SERIAL_MM
    select UNIMP
    select HISI_MISC
    select SSI
    select ALLWINNER_A10_PIT
    select I2C
    select ALLWINNER_I2C
    select OR_IRQ
    select ALLWINNER_SUN8I_EMAC
    select HISI_I2C
KCONFIG
    echo "  hw/arm/Kconfig: added ALLWINNER_V83X"
else
    for sym in ALLWINNER_A10_PIT I2C ALLWINNER_I2C OR_IRQ ALLWINNER_SUN8I_EMAC HISI_I2C; do
        if ! sed -n '/^config ALLWINNER_V83X$/,/^$/p' "$QEMU_DIR/hw/arm/Kconfig" | \
                grep -q "select $sym\$"; then
            sed -i "/^config ALLWINNER_V83X\$/,/^\$/{/select SSI\$/a\\    select $sym
}" "$QEMU_DIR/hw/arm/Kconfig"
            echo "  hw/arm/Kconfig: ALLWINNER_V83X now selects $sym"
        fi
    done
fi
for f in $(cd qemu && find hw -name 'aw-*.c' 2>/dev/null); do
    d=$(dirname "$f"); b=$(basename "$f")
    if ! grep -q "'$b'" "$QEMU_DIR/$d/meson.build"; then
        echo "system_ss.add(when: 'CONFIG_ALLWINNER_V83X', if_true: files('$b'))" \
            >> "$QEMU_DIR/$d/meson.build"
        echo "  $d/meson.build: added $b"
    fi
done
if ! grep -q "'allwinner-v83x.c'" "$QEMU_DIR/hw/arm/meson.build"; then
    echo "arm_ss.add(when: 'CONFIG_ALLWINNER_V83X', if_true: files('allwinner-v83x.c'))" \
        >> "$QEMU_DIR/hw/arm/meson.build"
    echo "  hw/arm/meson.build: added allwinner-v83x.c"
fi
# Allwinner V3s and V851s (hw/arm/allwinner-cam.c): the V831's devices at
# their addresses, so under the same ALLWINNER_V83X
if ! grep -q "'allwinner-cam.c'" "$QEMU_DIR/hw/arm/meson.build"; then
    echo "arm_ss.add(when: 'CONFIG_ALLWINNER_V83X', if_true: files('allwinner-cam.c'))" \
        >> "$QEMU_DIR/hw/arm/meson.build"
    echo "  hw/arm/meson.build: added allwinner-cam.c"
fi

# Fullhan (hw/arm/fullhan.c): ARM1176 / Cortex-A7 camera SoCs with
# DesignWare peripherals.  Its own devices are the hw/*/fh-*.c files, each
# built under FULLHAN.
if ! grep -q "^config FULLHAN$" "$QEMU_DIR/hw/arm/Kconfig"; then
    cat >> "$QEMU_DIR/hw/arm/Kconfig" <<'KCONFIG'

config FULLHAN
    bool
    default y
    depends on TCG && ARM
    select PTIMER
    select SERIAL_MM
    select UNIMP
    select SSI
    select SSI_M25P80
    select SD
    select HISI_MISC
    select I2C
    select XM_DWMAC
    select A15MPCORE
    select USB_DWC2
    select HISI_I2C
KCONFIG
    echo "  hw/arm/Kconfig: added FULLHAN"
else
    for sym in SD HISI_MISC I2C XM_DWMAC A15MPCORE USB_DWC2 HISI_I2C; do
        if ! sed -n '/^config FULLHAN$/,/^$/p' "$QEMU_DIR/hw/arm/Kconfig" | \
                grep -q "select $sym\$"; then
            sed -i "/^config FULLHAN\$/,/^\$/{/select SSI_M25P80\$/a\\    select $sym
}" "$QEMU_DIR/hw/arm/Kconfig"
            echo "  hw/arm/Kconfig: FULLHAN now selects $sym"
        fi
    done
fi
for f in $(cd qemu && find hw -name 'fh-*.c' 2>/dev/null); do
    d=$(dirname "$f"); b=$(basename "$f")
    if ! grep -q "'$b'" "$QEMU_DIR/$d/meson.build"; then
        echo "system_ss.add(when: 'CONFIG_FULLHAN', if_true: files('$b'))" \
            >> "$QEMU_DIR/$d/meson.build"
        echo "  $d/meson.build: added $b"
    fi
done
if ! grep -q "'fullhan.c'" "$QEMU_DIR/hw/arm/meson.build"; then
    echo "arm_ss.add(when: 'CONFIG_FULLHAN', if_true: files('fullhan.c'))" \
        >> "$QEMU_DIR/hw/arm/meson.build"
    echo "  hw/arm/meson.build: added fullhan.c"
fi
# shared models: FH8626V100's JPEG and H.264 (PAE) engines code with them
for b in jpeg-enc.c hantro-h264.c; do
    if ! grep -q "CONFIG_FULLHAN', if_true: files('$b')" \
            "$QEMU_DIR/hw/misc/meson.build"; then
        echo "system_ss.add(when: 'CONFIG_FULLHAN', if_true: files('$b'))" \
            >> "$QEMU_DIR/hw/misc/meson.build"
        echo "  hw/misc/meson.build: added $b for FULLHAN"
    fi
done

# Molchip (hw/arm/molchip.c): FY01 / FY10P DVR and NVR SoCs.  Its own
# devices are the hw/*/mc-*.c files.  The UART, AES engine and eFuse are
# Fullhan's (fh-*.c), so it needs FULLHAN; the Ethernet is axera-eqos.c and
# the I2C dw-i2c.c.
if ! grep -q "^config MOLCHIP$" "$QEMU_DIR/hw/arm/Kconfig"; then
    cat >> "$QEMU_DIR/hw/arm/Kconfig" <<'KCONFIG'

config MOLCHIP
    bool
    default y
    depends on TCG && ARM && FULLHAN
    select UNIMP
    select PTIMER
    select A15MPCORE
    select SSI
    select SSI_M25P80
    select HISI_I2C
    select AHCI_SYSBUS
    select USB_DWC2
    select EDID
KCONFIG
    echo "  hw/arm/Kconfig: added MOLCHIP"
fi
# mc-vdu and mc-vdu2 decode with libavcodec when it is there (pkg-config)
if ! grep -q MC_VDU_LIBAVCODEC "$QEMU_DIR/hw/misc/meson.build"; then
    cat >> "$QEMU_DIR/hw/misc/meson.build" <<'EOF'
mc_avcodec = dependency('libavcodec', version: '>=58', required: false)
mc_avutil = dependency('libavutil', version: '>=56', required: false)
if mc_avcodec.found() and mc_avutil.found()
  system_ss.add(when: 'CONFIG_MOLCHIP', if_true: [files('mc-vdu.c',
    'mc-vdu2.c'), mc_avcodec, mc_avutil,
    declare_dependency(compile_args: '-DMC_VDU_LIBAVCODEC')])
else
  system_ss.add(when: 'CONFIG_MOLCHIP', if_true: files('mc-vdu.c', 'mc-vdu2.c'))
endif
EOF
    echo "  hw/misc/meson.build: added mc-vdu.c, mc-vdu2.c"
fi
for f in $(cd qemu && find hw -name 'mc-*.c' 2>/dev/null); do
    d=$(dirname "$f"); b=$(basename "$f")
    if ! grep -q "'$b'" "$QEMU_DIR/$d/meson.build"; then
        echo "system_ss.add(when: 'CONFIG_MOLCHIP', if_true: files('$b'))" \
            >> "$QEMU_DIR/$d/meson.build"
        echo "  $d/meson.build: added $b"
    fi
done
# the shared JPEG codec behind mc-jpeg
for b in jpeg-enc.c jpeg-dec.c; do
    if ! grep -q "CONFIG_MOLCHIP', if_true: files('$b')" \
            "$QEMU_DIR/hw/misc/meson.build"; then
        echo "system_ss.add(when: 'CONFIG_MOLCHIP', if_true: files('$b'))" \
            >> "$QEMU_DIR/hw/misc/meson.build"
        echo "  hw/misc/meson.build: added $b for MOLCHIP"
    fi
done
if ! grep -q "CONFIG_MOLCHIP', if_true: files('axera-eqos.c')" \
        "$QEMU_DIR/hw/net/meson.build"; then
    echo "system_ss.add(when: 'CONFIG_MOLCHIP', if_true: files('axera-eqos.c'))" \
        >> "$QEMU_DIR/hw/net/meson.build"
    echo "  hw/net/meson.build: axera-eqos.c for MOLCHIP too"
fi
if ! grep -q "'molchip.c'" "$QEMU_DIR/hw/arm/meson.build"; then
    echo "arm_ss.add(when: 'CONFIG_MOLCHIP', if_true: files('molchip.c'))" \
        >> "$QEMU_DIR/hw/arm/meson.build"
    echo "  hw/arm/meson.build: added molchip.c"
fi

# Grain Media (hw/arm/grainmedia.c): FA626TE camera SoCs with Faraday
# peripherals.  Its own devices are the hw/*/gm-*.c files, each built
# under GRAINMEDIA; the Ethernet is QEMU's FTGMAC100.
if ! grep -q "^config GRAINMEDIA$" "$QEMU_DIR/hw/arm/Kconfig"; then
    cat >> "$QEMU_DIR/hw/arm/Kconfig" <<'KCONFIG'

config GRAINMEDIA
    bool
    default y
    depends on TCG && ARM
    select PTIMER
    select SERIAL_MM
    select UNIMP
    select SSI
    select SSI_M25P80
    select FTGMAC100
    select SDHCI
    select SD
    select I2C
    select USB_EHCI_SYSBUS
KCONFIG
    echo "  hw/arm/Kconfig: added GRAINMEDIA"
else
    for sym in SDHCI SD I2C USB_EHCI_SYSBUS; do
        if ! sed -n '/^config GRAINMEDIA$/,/^$/p' "$QEMU_DIR/hw/arm/Kconfig" | \
                grep -q "select $sym\$"; then
            sed -i "/^config GRAINMEDIA\$/,/^\$/{/select FTGMAC100\$/a\\    select $sym
}" "$QEMU_DIR/hw/arm/Kconfig"
            echo "  hw/arm/Kconfig: GRAINMEDIA now selects $sym"
        fi
    done
fi
# the scene in front of the camera (hisi-scene.c, docs/
# hisilicon-digital-twin.md) is Grain Media's too; a source set takes a
# file once, so this sits beside HISI_MISC's
if ! grep -q "CONFIG_GRAINMEDIA', if_true: files('hisi-scene.c')" \
        "$QEMU_DIR/hw/misc/meson.build"; then
    echo "system_ss.add(when: 'CONFIG_GRAINMEDIA', if_true: files('hisi-scene.c'))" \
        >> "$QEMU_DIR/hw/misc/meson.build"
    echo "  hw/misc/meson.build: added hisi-scene.c for GRAINMEDIA"
fi
for f in $(cd qemu && find hw -name 'gm-*.c' 2>/dev/null); do
    d=$(dirname "$f"); b=$(basename "$f")
    if ! grep -q "'$b'" "$QEMU_DIR/$d/meson.build"; then
        echo "system_ss.add(when: 'CONFIG_GRAINMEDIA', if_true: files('$b'))" \
            >> "$QEMU_DIR/$d/meson.build"
        echo "  $d/meson.build: added $b"
    fi
done
# shared models: the H.264 slice coder, the FTAES020, the JPEG scan coder
for b in hantro-h264.c fh-aes.c nvt-pixel.c; do
    if ! grep -q "CONFIG_GRAINMEDIA', if_true: files('$b')" \
            "$QEMU_DIR/hw/misc/meson.build"; then
        echo "system_ss.add(when: 'CONFIG_GRAINMEDIA', if_true: files('$b'))" \
            >> "$QEMU_DIR/hw/misc/meson.build"
        echo "  hw/misc/meson.build: added $b for GRAINMEDIA"
    fi
done
if ! grep -q "'grainmedia.c'" "$QEMU_DIR/hw/arm/meson.build"; then
    echo "arm_ss.add(when: 'CONFIG_GRAINMEDIA', if_true: files('grainmedia.c'))" \
        >> "$QEMU_DIR/hw/arm/meson.build"
    echo "  hw/arm/meson.build: added grainmedia.c"
fi
if ! grep -q "'grainmedia-gm8126.c'" "$QEMU_DIR/hw/arm/meson.build"; then
    echo "arm_ss.add(when: 'CONFIG_GRAINMEDIA', if_true: files('grainmedia-gm8126.c'))" \
        >> "$QEMU_DIR/hw/arm/meson.build"
    echo "  hw/arm/meson.build: added grainmedia-gm8126.c"
fi

# Rockchip RV1103 / RV1106 (hw/arm/rockchip.c): a Cortex-A7 with a GIC-400
# and the generic timer.  Its own devices are the hw/*/rk-*.c files, each
# built under ROCKCHIP_RV11XX.
if ! grep -q "^config ROCKCHIP_RV11XX$" "$QEMU_DIR/hw/arm/Kconfig"; then
    cat >> "$QEMU_DIR/hw/arm/Kconfig" <<'KCONFIG'

config ROCKCHIP_RV11XX
    bool
    default y
    depends on TCG && ARM
    select SERIAL_MM
    select UNIMP
    select SSI
    select SSI_M25P80
    select A15MPCORE
    select I2C
    select SD
    select PL330
    select USB_EHCI_SYSBUS
    select USB_OHCI_SYSBUS
    select OR_IRQ
    select USB_DWC3
    select BITBANG_I2C
    select AT24C
KCONFIG
    echo "  hw/arm/Kconfig: added ROCKCHIP_RV11XX"
else
    for sym in I2C SD PL330 USB_EHCI_SYSBUS USB_OHCI_SYSBUS OR_IRQ USB_DWC3 BITBANG_I2C AT24C; do
        if ! sed -n '/^config ROCKCHIP_RV11XX$/,/^$/p' "$QEMU_DIR/hw/arm/Kconfig" | \
                grep -q "select $sym\$"; then
            sed -i "/^config ROCKCHIP_RV11XX\$/,/^\$/{/depends on TCG \&\& ARM\$/a\\    select $sym
}" "$QEMU_DIR/hw/arm/Kconfig"
            echo "  hw/arm/Kconfig: ROCKCHIP_RV11XX now selects $sym"
        fi
    done
fi
for f in $(cd qemu && find hw -name 'rk-*.c' 2>/dev/null); do
    d=$(dirname "$f"); b=$(basename "$f")
    if ! grep -q "'$b'" "$QEMU_DIR/$d/meson.build"; then
        echo "system_ss.add(when: 'CONFIG_ROCKCHIP_RV11XX', if_true: files('$b'))" \
            >> "$QEMU_DIR/$d/meson.build"
        echo "  $d/meson.build: added $b"
    fi
done
# Other families' models of the same Synopsys cores: the DW APB watchdog
# (fh-wdt.c), the DWC EQOS GMAC (axera-eqos.c) and the DW MSHC
# (hisi-himci.c), the generic SPI NAND (ingenic-spinand.c) the RV1126
# boards boot from, and the shared HEVC, JPEG and H.264 encoders
# (hevc-enc.c, jpeg-enc.c, hantro-h264.c) behind rk-vepu540c, and the JPEG
# decoder (jpeg-dec.c) behind rk-vdpu2.  A source set lists a file once,
# whichever symbols add it.
for f in watchdog/fh-wdt.c net/axera-eqos.c misc/hisi-himci.c \
         block/ingenic-spinand.c misc/hevc-enc.c misc/jpeg-enc.c \
         misc/hantro-h264.c misc/jpeg-dec.c; do
    d=hw/$(dirname "$f"); b=$(basename "$f")
    if ! grep -q "CONFIG_ROCKCHIP_RV11XX', if_true: files('$b')" \
            "$QEMU_DIR/$d/meson.build"; then
        echo "system_ss.add(when: 'CONFIG_ROCKCHIP_RV11XX', if_true: files('$b'))" \
            >> "$QEMU_DIR/$d/meson.build"
        echo "  $d/meson.build: $b for ROCKCHIP_RV11XX too"
    fi
done
if ! grep -q "'rockchip.c'" "$QEMU_DIR/hw/arm/meson.build"; then
    echo "arm_ss.add(when: 'CONFIG_ROCKCHIP_RV11XX', if_true: files('rockchip.c'))" \
        >> "$QEMU_DIR/hw/arm/meson.build"
    echo "  hw/arm/meson.build: added rockchip.c"
fi

# Realtek RTS39xx: Lexra RLX4181/Taroko MIPS camera SoCs (WIP).
for f in $(cd qemu && find hw -name 'realtek-rts*' -o -name 'rts-*'); do
    cp "qemu/$f" "$QEMU_DIR/$f"
done
if ! grep -q "^config REALTEK_RTS$" "$QEMU_DIR/hw/mips/Kconfig" 2>/dev/null; then
    cat >> "$QEMU_DIR/hw/mips/Kconfig" <<'KCONFIG'

config REALTEK_RTS
    bool
    default y
    depends on MIPS && !MIPS64 && TCG
    select SERIAL_MM
    select OR_IRQ
    select SSI
    select SSI_M25P80
    select I2C
    select SD
    select USB_EHCI_SYSBUS
    select USB_OHCI_SYSBUS
KCONFIG
    echo "  hw/mips/Kconfig: added REALTEK_RTS"
fi
if ! grep -q "'realtek-rts.c'" "$QEMU_DIR/hw/mips/meson.build" 2>/dev/null; then
    echo "mips_ss.add(when: 'CONFIG_REALTEK_RTS', if_true: files('realtek-rts.c'))" \
        >> "$QEMU_DIR/hw/mips/meson.build"
    echo "  hw/mips/meson.build: added realtek-rts.c"
fi
# its H.264 encoder is the Hantro H1 that Xiongmai's parts carry; the slice
# and JPEG coders and the scene are the shared ones
for f in gpio/rts-gpio misc/rts-ddrc misc/rts-sysctl misc/rts-xb2 net/rts-r8168 \
         sd/rts-sdhc ssi/rts-qspi misc/rts-isp misc/rts-jpgenc misc/rts-osd2 \
         misc/rts-crypto misc/rts-audio misc/xm-h1 misc/hantro-h264 \
         misc/jpeg-enc misc/hisi-scene dma/fh-ahb-dmac i2c/dw-i2c; do
    # from xm-h1 on they are listed already, for other families: match the line
    if ! grep -q "REALTEK_RTS.*'${f##*/}.c'" "$QEMU_DIR/hw/${f%/*}/meson.build"; then
        echo "system_ss.add(when: 'CONFIG_REALTEK_RTS', if_true: files('${f##*/}.c'))" \
            >> "$QEMU_DIR/hw/${f%/*}/meson.build"
        echo "  hw/${f%/*}/meson.build: added ${f##*/}.c"
    fi
done

# Ingenic T-series: little-endian XBurst MIPS camera SoCs (hw/mips/ingenic.c),
# the one non-ARM family.  It shares the LZMA decoder with Novatek.  Same
# guarded appends as the ARM families, for a fresh tree and an existing one.
mkdir -p "$QEMU_DIR/include/hw/mips"
for f in $(cd qemu && find hw include -name 'ingenic*' 2>/dev/null); do
    cp "qemu/$f" "$QEMU_DIR/$f"
done
cp qemu/hw/arm/nvt-lzma.c           "$QEMU_DIR/hw/arm/"
cp qemu/include/hw/arm/nvt-lzma.h   "$QEMU_DIR/include/hw/arm/"
if ! grep -q "^config INGENIC$" "$QEMU_DIR/hw/mips/Kconfig"; then
    cat >> "$QEMU_DIR/hw/mips/Kconfig" <<'KCONFIG'

config INGENIC
    bool
    default y
    depends on MIPS && !MIPS64 && TCG
    select SERIAL_MM
    select UNIMP
    select SSI
    select SSI_M25P80
    select SD
    select I2C
    select USB_DWC2
    select SDHCI
    select BITBANG_I2C
    select DEVICE_TREE
    select AHCI_SYSBUS
KCONFIG
    echo "  hw/mips/Kconfig: added INGENIC"
fi
for sym in USB_DWC2 SDHCI BITBANG_I2C DEVICE_TREE AHCI_SYSBUS; do
    if ! sed -n '/^config INGENIC$/,/^$/p' "$QEMU_DIR/hw/mips/Kconfig" | \
            grep -q "select $sym\$"; then
        sed -i "/^config INGENIC\$/,/^\$/{/select I2C\$/a\\    select $sym
}" "$QEMU_DIR/hw/mips/Kconfig"
        echo "  hw/mips/Kconfig: INGENIC now selects $sym"
    fi
done
# Each file's own CONFIG_INGENIC line, not just its name: ingenic-avpu.c is
# also Anyka's EV300 encoder (CONFIG_ANYKA, added above), and a fresh tree
# that matched the name alone left it out of the MIPS build.
for f in $(cd qemu && find hw -name 'ingenic*.c' ! -path 'hw/mips/*' 2>/dev/null); do
    d=$(dirname "$f"); b=$(basename "$f")
    if ! grep -q "CONFIG_INGENIC', if_true: files('$b')" \
            "$QEMU_DIR/$d/meson.build"; then
        echo "system_ss.add(when: 'CONFIG_INGENIC', if_true: files('$b'))" \
            >> "$QEMU_DIR/$d/meson.build"
        echo "  $d/meson.build: added $b"
    fi
done
# shared coders for the VPU (ingenic-vpu.c): H.264 slices, H.265 slices, JPEG
for b in hantro-h264.c hevc-enc.c jpeg-enc.c; do
    if ! grep -q "CONFIG_INGENIC', if_true: files('$b')" \
            "$QEMU_DIR/hw/misc/meson.build"; then
        echo "system_ss.add(when: 'CONFIG_INGENIC', if_true: files('$b'))" \
            >> "$QEMU_DIR/hw/misc/meson.build"
        echo "  hw/misc/meson.build: added $b for INGENIC"
    fi
done
if ! grep -q "'ingenic.c'" "$QEMU_DIR/hw/mips/meson.build"; then
    echo "mips_ss.add(when: 'CONFIG_INGENIC', if_true: files('ingenic.c', '../arm/nvt-lzma.c'))" \
        >> "$QEMU_DIR/hw/mips/meson.build"
    echo "  hw/mips/meson.build: added ingenic.c"
fi

# ── 4. Patch QEMU SD card model to accept 1.8V ─────────────────────────
# The EV300 kernel DT forces UHS-I / HS200 1.8V signaling.  QEMU's SD
# card model rejects 1.8V by default.  Patch it to accept 1.8V and
# advertise the capability in OCR so card enumeration succeeds.
if ! grep -q '1701.*2000' "$QEMU_DIR/hw/sd/sd.c"; then
    sed -i '/case 2001 \.\.\. 3000:/i\    case 1701 ... 2000: /* SD_VOLTAGE_1_8V */' \
        "$QEMU_DIR/hw/sd/sd.c"
    sed -i 's/sd->ocr = R_OCR_VDD_VOLTAGE_WIN_HI_MASK;/sd->ocr = R_OCR_VDD_VOLTAGE_WIN_HI_MASK | R_OCR_ACCEPT_SWITCH_1V8_MASK;/' \
        "$QEMU_DIR/hw/sd/sd.c"
    echo "  patched hw/sd/sd.c (1.8V voltage support)"
else
    echo "  hw/sd/sd.c already patched"
fi

# ── 5. Build ────────────────────────────────────────────────────────────
# arm-softmmu covers V1–V5 IPC and DVR/NVR (32-bit ARMv7-a / ARM926).
# aarch64-softmmu adds Hi3798CV200 STB (Cortex-A53, ARMv8-a, 64-bit).
# mipsel-softmmu adds the Ingenic T-series (XBurst, little-endian MIPS32).
echo "Building QEMU (arm + aarch64 + mipsel targets)..."
cd "$QEMU_DIR"
mkdir -p build && cd build
# Reconfigure if the existing build was scoped to arm-softmmu only.
if [ -f build.ninja ] && ! grep -q "mipsel-softmmu" config-host.mak 2>/dev/null; then
    rm -f config-host.mak
fi
if [ ! -f config-host.mak ]; then
    ../configure --target-list=arm-softmmu,aarch64-softmmu,mipsel-softmmu --disable-docs
fi
ninja -j$(nproc)

echo ""
echo "Done! Verify:"
echo "  ./qemu-src/build/qemu-system-arm     -machine help | grep hi3516"
echo "  ./qemu-src/build/qemu-system-aarch64 -machine help | grep hi3798"
echo "  ./qemu-src/build/qemu-system-mipsel  -machine help | grep ingenic"
