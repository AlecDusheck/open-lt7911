# open-lt7911

A open source implementation of the firmware for the Lontium LT7911EXC USB-C/DisplayPort to MIPI CSI-2 video bridge, written in C for the chip's 8051
core and built with [SDCC](https://sdcc.sourceforge.net/).

This project provides a firmware reimplementation based on the LT7911EXC's hardware architecture, register interfaces, and expected device behavior. It is intended to serve as a functional, understandable, and modifiable reference for operating the chip without relying on the manufacturer's firmware.

It receives DisplayPort over USB-C (DP Alt Mode, with USB Power Delivery on the data port and pass-through from a
second power port), serves the EDID, and sends the video out over MIPI. A host talks to it over I2C: the status
registers, the interrupt pin and the flash layout are described in `firmware/regs.h`.

The implementation has been tested and validated on LT7911EXC hardware. While it provides the core functionality required to operate the device, its behavior and feature coverage may differ from the manufacturer's firmware. It is intended as a reference implementation rather than a drop-in, feature-identical replacement.

## Build

With [Nix](https://nixos.org/):

    nix build            # result/lt7911exc_fw.bin and lt7911exc_fw.env (sha256, CRC, version)
    nix build .#firmware # the image and the linker map only
    nix develop          # a shell with SDCC

The build fails if the image does not fit the flash or if the worst-case stack depth nears the top of IRAM
(`firmware/default.nix`).

`build.env` holds the firmware version and the default identity (USB IDs, EDID manufacturer, product, serial and
monitor name). Another flake can build with its own identity through `lib.firmware { pkgs, edid, usb }`.

### Without Nix

With SDCC installed, a quick build in `firmware/` with `build.env`'s default identity hardcoded (the EDID name is
"Gemba Edge" as 13 bytes, padded with a newline and spaces):

```sh
cd firmware
defs="-DFW_VERSION_0=71 -DFW_VERSION_1=83 -DFW_VERSION_2=1 \
  -DUSB_VID=0x1d6b -DUSB_PID=0x0104 -DUSB_BCD=0x0623 -DEDID_PRODUCT=0 -DEDID_SERIAL=0 \
  -DEDID_MANUFACTURER_0=76 -DEDID_MANUFACTURER_1=78 -DEDID_MANUFACTURER_2=88 -DEDID_MANUFACTURER_3=10 \
  -DEDID_NAME_0=71 -DEDID_NAME_1=101 -DEDID_NAME_2=109 -DEDID_NAME_3=98 -DEDID_NAME_4=97 -DEDID_NAME_5=32 \
  -DEDID_NAME_6=69 -DEDID_NAME_7=100 -DEDID_NAME_8=103 -DEDID_NAME_9=101 -DEDID_NAME_10=10 \
  -DEDID_NAME_11=32 -DEDID_NAME_12=32"
cflags="-mmcs51 --model-large --std-c99 --opt-code-size --nooverlay --int-long-reent --float-reent --peep-file peep.def"
lib=/usr/share/sdcc/lib   # or /opt/homebrew/share/sdcc/lib

for f in *.c; do sdcc $cflags $defs -c $f; done
sdcc $cflags --nostdlib --code-size 0xFFFC --iram-size 0x100 --xram-loc 0x0001 --xram-size 0x1FFF *.rel \
  $lib/large-stack-auto/{libint,liblong,libfloat}.lib $lib/large/libsdcc.lib $lib/large/mcs51.lib -o fw.ihx
makebin -p -s 65536 fw.ihx fw.bin
```

This skips the Nix build's stack-depth and input checks; `nix build` is the real one.

## Licence

GPL-2.0-only; see [LICENSE](LICENSE). The image links SDCC's runtime library, which is GPL with a linking exception.
