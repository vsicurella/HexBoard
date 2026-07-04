# HexBoard RP2040 build target.
#
# freq=133 (stock clock) is deliberate: the previous freq=250 overclock
# hard-froze core 0 on real hardware whenever the piezo buzzer's PWM
# output was switching (electrical noise vs. marginal XIP timing; the
# RAM-resident audio core kept playing while the flash-executing core
# died at random instructions). Verified by A/B testing on a V1.2
# board: 250 MHz + buzzer = freeze within seconds, 133 MHz = stable.
# If restoring the overclock for high-polyphony headroom, it must be
# re-validated with the buzzer enabled (consider a core-voltage bump).
FQBN = rp2040:rp2040:generic:flash=16777216_8388608,freq=133,opt=Small,os=none,profile=Disabled,rtti=Disabled,stackprotect=Disabled,exceptions=Disabled,dbgport=Disabled,dbglvl=None,boot2=boot2_generic_03h_4_padded_checksum,usbstack=tinyusb,ipbtstack=ipv4only,uploadmethod=default
# 8-bit PWM audio is the configuration validated stable with the buzzer
# at 133 MHz (and matches the shipped-firmware behavior). 9/10-bit
# remain selectable but were not re-validated after the clock change.
PWM_BITS ?= 8
BUILD_PROPERTIES = --build-property compiler.cpp.extra_flags="-DPWM_BITS=$(PWM_BITS)"

build/build.ino.uf2: build/build.ino Makefile
	arduino-cli compile -b $(FQBN) $(BUILD_PROPERTIES) --output-dir build build

build/build.ino: src/HexBoard.ino | build
	cp src/HexBoard.ino build/build.ino

build:
	mkdir -p build

/run/media/*/RPI-RP2/INFO_UF2.TXT:
	echo "Mounting device"
	udisksctl mount -b /dev/disk/by-label/RPI-RP2

install: build/build.ino.uf2 /run/media/*/RPI-RP2/INFO_UF2.TXT
	echo "Trying to copy into mounted device"
	cp build/build.ino.uf2 /run/media/*/RPI-RP2/
	echo "Installed."
	sleep 7
	echo "Rebooted."
