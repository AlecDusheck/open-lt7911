# open-lt7911

A open source implementation of the firmware for the Lontium LT7911EXC USB-C/DisplayPort to MIPI CSI-2 video bridge, written in C for the chip's 8051
core and built with [SDCC](https://sdcc.sourceforge.net/).

This is a firmware reimplementation based on the LT7911EXC's architecture, registers, etc. View this as a functional, understandable, and modifiable reference without relying on the manufacturer's firmware.

It receives DisplayPort over USB-C (DP Alt Mode/PD on the data port and pass-through from a
second power port), serves the EDID, and sends the video out over MIPI. A host talks to it over I2C: see `firmware/regs.h` for register details.

open-lt7911 has been validated on LT7911EXC hardware. While it provides core functionality, its behavior and feature coverage **may** differ from the manufacturer's firmware. It is intended as a reference implementation rather than a drop-in replacement.

## Non-factory features

What this firmware does that the manufacturer's does not:

| Feature | What it does | Where |
|---|---|---|
| Adaptive-Sync (variable refresh) | The DPCD advertises MSA timing ignored and Adaptive-Sync SDP, so a source may stretch frames. The stable state rides out recovery-lock losses while the stream clock holds within 1/256 of its value at lock. With a continuous-frequency range in the EDID, macOS offers variable refresh down to 1 Hz. | `dprx.c`, `dprx_aux.c`; ridden-out losses counted at E0:9F |
| Host OS marker | Latches two DP-AUX requests that only Apple DCP hosts (Mac, iPad, Asahi) make at link bring-up: an I²C-over-AUX probe of DisplayID (0x52) and a native read of DPCD 0x0303C. 0x83 means an Apple host. | E0:A8, cleared on unplug |
| Software replug | A host command runs a Type-C ErrorRecovery on the data port, so the source detaches and attaches again without touching the cable. | Write `HOST_CMD_REPLUG` (0x01) to E0:B1 |
| Build-time identity | The firmware version, the USB IDs in PD Discover Identity, and the built-in EDID's manufacturer, product, serial and name come from `build.env`. | `build.env`, `lib.firmware` |
| HPD in any power role | DP Configure raises HPD whether the bridge is the power source or sink. | `pd_vdm.c` |
| No Nintendo Switch dock protocol | The dock VDMs (VID 057e) are gone. | `pd_vdm.c` |

## Build

With [Nix](https://nixos.org/):

    nix build            # result/lt7911exc_fw.bin and lt7911exc_fw.env (sha256, CRC, version)
    nix build .#firmware # the image and the linker map only
    nix develop          # a shell with SDCC

The build fails if the image does not fit the flash or if the worst-case stack depth nears the top of IRAM
(`firmware/default.nix`).

`build.env` holds the firmware version and the default identity (USB IDs, EDID manufacturer, product, serial and
monitor name). Another flake can build with its own identity through `lib.firmware { pkgs, edid, usb }`.

### Without Nix (not recommended)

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

This skips the Nix build's stack-depth and input checks; please just use Nix.

## Licence

GPL-2.0-only; see [LICENSE](LICENSE). The image links SDCC's runtime library, which is GPL with a linking exception.

I may be open to changing the license to something more permissive in the future. 
