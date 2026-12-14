# System config outside the repo (copies, 2026-11-14)

Files placed on the Orange Pi 5 by hand during bring-up. Paths mirror the real ones
(`sysconfig/etc/...` → `/etc/...`). These are copies for reference/restore, not live files.

| File | Purpose |
|---|---|
| `etc/kernel/cmdline` | Kernel command line, incl. `usb-storage.quirks=0bda:1a2b:i` (WiFi dongle fake CD-ROM). Run `sudo u-boot-update` after editing. |
| `etc/default/u-boot` | Device-tree overlays: I2C5-M3 + `hunker-i2c5-400k` (see `boot/`). Run `sudo u-boot-update` after editing. |
| `etc/systemd/network/80-can0.network` | `can0` at 1 Mbit/s at boot |
| `etc/modprobe.d/8851bu.conf` | Quiet the RTL8851BU WiFi driver's logging |
| `etc/udev/rules.d/61-hunker-ax900-no-bt.rules` | Switch off the AX900's dead Bluetooth half so BlueZ only uses the UB500 |
| `etc/udev/rules.d/60-gpio.rules` | `/dev/gpiochip*` → group `gpio` |
| `etc/udev/rules.d/74-hunker-joystick-input-acl.rules` | Give group `input` read/write on the game controller nodes (the seat ACL sometimes left it `group::---`, so joy_node could not open the controller) |
| `etc/u-boot-menu/conf.d/hunker.conf` | `U_BOOT_PROMPT="0"`: no 2 s U-Boot menu wait (overrides Ubuntu's `/usr/share/u-boot-menu/conf.d/ubuntu.conf`) |
| `etc/security/limits.d/90-hunker-rtprio.conf` | Real-time priority for `viking` |
| `usr/src/rtl8851bu-1.0/dkms.conf` | Our DKMS config for the WiFi driver |

Not copied: the NetworkManager `Hotspot` profile (root-only, and it contains the WiFi password).
Other manual steps: `groupadd gpio`, `usermod -aG gpio,i2c,input viking`.
