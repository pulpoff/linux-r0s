Linux 7.3 for the Samsung Galaxy S22 (r0s, SM-S901B)
====================================================

Mainline Linux for the Samsung Galaxy S22 (SM-S901B, codename r0s, Exynos 2200), the kernel of the
phone's [VibeOS](https://vibeos.top) port. It is JeyKul's [s22u-mainline](https://github.com/JeyKul/s22u-mainline),
the Exynos 2200 work for the Galaxy S22 Ultra (b0s), with a board for the S22. The phone boots VibeOS
from its own storage on all 8 cores at the stock clocks, reads its battery and charges, and runs
GNOME on its touchscreen, composited on its Xclipse 920 GPU, with panel brightness and Wi-Fi.
Bluetooth, sound, the modem, haptics and sleep are not done yet: the work on them, and on the other
parts that are built but have not run on the phone, is on the `wip/*` branches.

The tree is mainline **v7.3** (one snapshot commit) plus JeyKul's commits and the S22 changes below,
each its own commit on `main`.

Releases
========

None yet. `main` is the kernel the phone runs, build #14 (7.3.0-b0s+), with the suspend-to-idle
guard added. Each `wip/*` branch is `main` plus one piece of work, one commit a feature.

What works
==========

| Part | State |
| --- | --- |
| Boot | BOOT holds uniLoader, this kernel and its initramfs. S-Boot starts uniLoader, which hands the kernel this tree's DT (S-Boot never sees it). The root file system is VibeOS's rootfs image on the userdata partition, loop-mounted by the initramfs. The phone boots with `r0s/cmdline`: quietly, with VibeOS's boot logo on the panel until the desktop. A panic reboots the phone after 10 s (`panic=10`), and early in the boot the initramfs sets the reboot reason to recovery, so such a reboot lands in TWRP; the reason is set back to normal once the system is up. The kernel's in-tree modules (`r0s/kernel.config`) are installed and load from /lib/modules |
| CPUs | all 8 cores (4 Cortex-A510, 3 Cortex-A710, 1 Cortex-X2), frequency scaling (schedutil) through the ACPM firmware up to the stock maxima: 1.824 GHz on the A510s, 2.52 GHz on the A710s and 2.8 GHz on the X2 |
| RAM | all 8 GB, about 7.0 GB usable after the firmware's carve-outs. The hypervisor's early memory at the top of RAM is reserved, so no `mem=` cap is needed |
| Storage | UFS through the Exynos 2200 UFS host and PHY (HS-G4, two lanes); VibeOS boots from it |
| USB | device mode (dwc3, high speed): NCM networking and an ACM serial console |
| Touchscreen | the STM FTS2BA61Y on SPI2 (stm-fts-spi): it drives GNOME |
| Charging | the MAX77705 charger and its fuel gauge: battery level, voltage, current and the charging state read, and the phone charges. The DT's limits are at or below stock's (4.4 V float, stock 4.42 V; 3.15 A fast charge, as stock), and its battery capacity is the S22's 3700 mAh |
| PMIC | the S2MPS25 through ACPM: the power and volume-down keys and the RTC; the S2MPS26's GPIOs switch the Wi-Fi |
| Temperatures | the three CPU clusters through ACPM's TMU, and the battery, charger and USB thermistors through the PMIC's ADC, as thermal zones |
| Reboot | normal and into recovery (TWRP) through the PMU's reboot-reason register (PANIC_INFORM, as stock's sec-reboot writes it). No other reasons are mapped, so nothing lands the phone in download mode |
| Kernel log | pstore/ramoops (4 MiB near the top of RAM): with the earlier, verbose command line the kernel log of a boot survived the reboot after it; not yet checked with the quiet one |
| Display | simpledrm on the framebuffer S-Boot leaves running: 1080x2340, GNOME at 300 % (VibeOS sets the scale in monitors.xml). On idle the screen goes dark (the DRM connector goes DPMS off) while USB networking stays up, and it wakes with the GPU still working; the backlight's sysfs keeps reading the level it had |
| Brightness | the panel's DCS 51h through the DSI link S-Boot left running, with nothing re-initialised (`exynos2200_dcs_bl`, a module): 256 steps (Samsung's table, 2 to 500 nits), read back from the panel as sent, a raw backlight (`s6e3fac`, 0 to 255). VibeOS's shell drives it: its Brightness property, which the quick-settings slider sets, gave 28 of 255 at 0.30 and 168 at 0.80. gsd-power refuses this backlight (it logs `assertion 'max > min' failed`), which VibeOS does not use for the panel |
| GPU | Xclipse 920 through amdgpu as an emulated PCI device (JeyKul's work), with its firmware read at runtime from the phone's own vendor_boot partition. The ring and IB tests pass, RADV reports Vulkan 1.4, and GNOME Shell composites on radeonsi through a patched Mesa (JeyKul's Xclipse patch, not in this repository), scanning out through simpledrm. VibeOS's userspace brings the GPU up at boot: power and firmware through the G3D driver, then amdgpu, a module |
| Wi-Fi | QCA6490 (WCN6855 hw2.1) on PCIe channel 0 at gen1 x1 through ath11k, with the phone's own Android firmware read at runtime from its vendor partition. The board file is picked by Samsung's cnss2 rule (`bdwlang.elf` on this phone). It scans and connects on 5 GHz. Unloading ath11k_pci crashes the firmware (RDDM); loading it again brings Wi-Fi back. VibeOS's userspace brings it up at boot, after the desktop, and NetworkManager connects with the phone's own MAC from its efs partition |
| Sleep, first steps | the suspend-to-idle guard (`exynos2200-sleep-guard`, a module) bounds and logs suspend-to-idle and keeps the devices that cannot sleep yet out of it (the UFS host, the watchdog, the HSI1 and VTS pin controllers). With it, pm_test's freezer and devices steps pass: the tasks freeze, the devices suspend and resume, and USB, UFS and Wi-Fi work after it. A real suspend is not tested yet; VibeOS keeps the sleep targets masked |

Run on the phone, not done yet
==============================

| Part | Branch | State |
| --- | --- | --- |
| Sound | `wip/sound` | the ABOX audio block driven from the AP, the AUD power domain with stock's sequence, the two CS35L41 amps (earpiece and loudspeaker) and the sound card. AUD comes up and both amps probe, but ABOX's playback DMA never completes its first read, from DRAM or from ABOX's SRAM, with or without stock's firmware step. Booting ABOX's own firmware (debugfs) is built, not yet run. Tested as modules with the DT nodes as a runtime overlay |
| Modem | `wip/modem` | the Shannon S5000AP inside the SoC, a port of the Galaxy S10e's driver, with the stock DT's modem nodes. It loads, maps the CP's memory and registers its devices, and a dry run of the boot ioctls passes every step; the first real boot stopped at its first step. The boot order of Samsung's s5e9925 driver, which follows from that, is built, not yet run |
| Bluetooth | `wip/bluetooth` | the QCA6490's Bluetooth on UART1 (the DT node is in kernel #14's DT, not in `main`'s) and a test build of hci_qca/btqca. The controller answers at 115200 baud and takes the rampatch and the NVM, but ignores the switch to 3 Mbaud, and after the NVM it does not answer an HCI reset and starts a memory dump; hci0 stays down |
| Haptics | `wip/haptics-full` | the motor's Cirrus Logic CS40L26A on a bit-banged I2C bus (i2c-gpio on gpc9-0/1, about 25 kHz; mainline has no Exynos I3C master), its reset line kept released by a gpio-hog. With these DT nodes as a runtime overlay on kernel #14 the chip answers (CS40L26 A, DEVID 0x40a260, REVID 0xa1), and a ROM effect started from userspace through /dev/i2c-N buzzes the motor. The drivers, `cs40l26-rom` (force feedback from the chip's ROM effects) and `cs40l26-vibra` (the phone's own RAM firmware through cs_dsp, read at runtime from its vendor partition), and the chip's DT node are built, not yet run |

Built, not yet run on the phone
===============================

| Part | Branch | State |
| --- | --- | --- |
| Sleep, kernel side | `wip/sleep` | the UFS host kept running in level 0 sleep, no sleep save of the HSI1 and VTS pin controllers (the guard on `main` holds them instead), and an optional DCS display off (28h) while the backlight is blanked |
| USB host | `wip/usb` | dwc3 dual role, starting as a peripheral, for max77705_usbc to switch, and load-time limits for max77705_usbc's sink policy. max77705_usbc (JeyKul's) has not run on the S22 |
| NFC | `wip/nfc` | the NXP SN220 on HSI2C 28 through nxp-nci, its 1.8 V supply kept on; nxp-nci logs the controller's NCI and firmware versions |
| GNSS | `wip/gnss` | the Kepler GNSS inside the SoC: power, firmware load and IPC with the `/dev/gnss_ipc` interface of Samsung's driver, for the phone's own GNSS daemon. Its DT node is not in the tree yet |
| Sensors | `wip/sensors` | the touchscreen's ear detection as an IIO proximity sensor, and the context hub (CHUB): its boot, with the accelerometer and the gyroscope over IIO, from its firmware read at runtime from the vendor partition. CHUB's DT node is not in the tree yet |
| Cameras | `wip/camera` | the S2MPB02 camera PMIC, the sensor clocks' Q-channel requests and a tool that powers one sensor up and reads its ID. There is no camera driver |

Not yet
=======

A native DECON/DSIM KMS: without it there is no vblank, and every frame is a CPU copy into the
framebuffer. Deep sleep (PSCI SYSTEM_SUSPEND) and CPU idle states. USB host mode and USB PD (see
`wip/usb`). The light sensor, the cameras' image path, the fingerprint reader, the watchdog and
DisplayPort.

Branches
========

* `main`: what runs on the phone.
* `wip/sleep`, `wip/haptics-full`, `wip/usb`, `wip/nfc`, `wip/gnss`, `wip/sensors`, `wip/camera`,
  `wip/sound`, `wip/modem`, `wip/bluetooth`: each one `main` plus one piece of work, as in the tables
  above. A feature moves to `main` once it works on the phone.

Changes on top of v7.3
======================

From JeyKul's [s22u-mainline](https://github.com/JeyKul/s22u-mainline), its `linux-patches/` at commit
`89acf3da`: 80 commits, by JeyKul and two by hacen, with their authors, dates and code.

* `phy: samsung-ufs` and `scsi: ufs: exynos`: the Exynos 2200 UFS PHY and host variant (hacen's).
* `firmware: samsung: acpm` and `mailbox: exynos`: the Exynos 2200's ACPM, with its DVFS, PMIC and
  ADC calls and a debugfs for DVFS requests.
* `regulator: s2mps25-acpm`: the S2MPS25, S2MPS26 and S2MPM07 PMICs over ACPM: rails, the power and
  volume-down keys, the RTC and the S2MPS26's GPIOs.
* `clk: samsung: clk-acpm`: the Exynos 2200's DVFS domains.
* `thermal: samsung: exynos2200_acpm_tmu`: CPU thermal zones from ACPM's TMU.
* `iio: adc: s2mps25-gpadc`: the PMIC's ADC through ACPM, for the thermistors.
* `spi: s3c64xx`: the Exynos 2200.
* `tty: samsung`: the USI v2 reset of UARTs without a USI node.
* `Input: stm-fts-spi`: the STM FTS touchscreen on SPI. `Input: wacom_w90xx`: the S22 Ultra's S Pen.
* `power: supply: max77705_charger`, `mfd: max77705` and `usb: typec: max77705_usbc`: the charger
  with an OTG VBUS regulator, and the MAX77705's Type-C and PD block with DisplayPort alternate mode.
* `phy: exynos5-usbdrd` and `phy: samsung: exynos2200-usbdp`: USB 3 through the USBDP combo PHY.
* `soc: samsung: exynos2200-g3d`: the GPU's power, firmware boot and DVFS governor.
* `PCI: exynos2200-gpu`: an emulated PCI host for the GPU. `PCI: exynos2200`: the HSI1 PCIe host
  of the Wi-Fi channel.
* `drm/amdgpu`: the Xclipse 920, with work-in-progress capture and patch switches.
* `drm/sysfb: simpledrm`: a 256-byte aligned dumb-buffer pitch, for radeonsi's imports.
* `drm/exynos2200`: the DSIM takeover, a DECON0/DPP0 KMS driver and a DisplayPort test driver, all
  off on the S22.
* `wifi: brcmfmac`: the S22 Ultra's BCM4389.
* `efi/earlycon`: plain framebuffers and a no-scroll mode.
* `arm64`: a direct boot from S-Boot for the S22 Ultra (`ARM64_B0S_DIRECT_BOOT`, off here).
* `arm64: dts: exynos`: the S22 Ultra (`exynos2200-b0s`), and the CL0 watchdog in the SoC's dtsi.

For the S22:

* `clk: samsung: clk-acpm`: the clock provider registered on the ACPM IPC node, so cpufreq-dt finds
  the CPU clocks.
* `drm/exynos2200: exynos2200_dcs_bl`: the S22's panel brightness by DCS over the DSI link S-Boot
  left running, as a raw backlight that mutter pairs with simpledrm's output.
* `PCI: exynos2200`: the PHY and PCS values for a Qualcomm endpoint (`samsung,qcom-endpoint`) and an
  optional `wlan` supply, for the QCA6490.
* `soc: samsung: exynos2200-sleep-guard`: the suspend-to-idle guard for bringing up sleep.
* `arm64: dts: exynos: exynos2200-r0s`: the S22's board: the simple-framebuffer, the 8 GiB and the
  hypervisor's early memory, ramoops, USB device mode, the stock CPU maxima, the touchscreen, the
  reboot reasons, the DCS backlight node, the Wi-Fi channel and the battery's 3700 mAh.
* `r0s/kernel.config`: the configuration as the phone runs kernel #14, with the backlight and the
  sleep guard as modules. `r0s/cmdline`: the command line the phone boots with.

Building
========

    mkdir -p out && cp r0s/kernel.config out/.config
    make ARCH=arm64 CROSS_COMPILE=aarch64-linux-gnu- O=out olddefconfig
    make ARCH=arm64 CROSS_COMPILE=aarch64-linux-gnu- O=out -j$(nproc) Image modules exynos/exynos2200-r0s.dtb

The configuration was made with Debian trixie's `aarch64-linux-gnu-gcc` 14.2.0-19. Its `LOCALVERSION`
is `-b0s`, as in JeyKul's tree, so the kernel release is `7.3.0-b0s+`.

`r0s/cmdline` is the command line; uniLoader passes it in the DT's /chosen bootargs. It needs
`arm64.nomte arm64.nosve arm64.nompam`: Samsung's hypervisor traps the MTE, SVE and MPAM registers,
and without them the boot hangs silently in CPU feature detection (JeyKul's finding on the S22
Ultra). `clk_ignore_unused pd_ignore_unused` keep the clocks and power domains S-Boot left on.

The boot chain (uniLoader and the initramfs) is not in this repository.

Firmware
--------

No vendor firmware is in this repository. The GPU's firmware is read at runtime from the phone's own
vendor_boot partition, and the Wi-Fi's from its own vendor partition, into a tmpfs; so is, on the
`wip/*` branches, the firmware of the haptic driver, the sensor hub and ABOX.

Credits
=======

* [JeyKul](https://github.com/JeyKul)'s [s22u-mainline](https://github.com/JeyKul/s22u-mainline): the
  Exynos 2200 work this tree is built on (ACPM, the PMICs, DVFS and thermal, the touchscreen, the
  charger and Type-C, the PCIe host, the GPU on amdgpu, and the Mesa patch for it).
* hacen ([hacenbm144-spec](https://github.com/hacenbm144-spec)): the Exynos 2200 UFS PHY and host
  variant, and part of the USB 3 work.
* dd6ds's Ubuntu Touch port for the S22, [ubtouch_Samsung_S22](https://github.com/dd6ds/ubtouch_Samsung_S22):
  details of the S22's board.
* Ivaylo Ivanov: mainline's Exynos 2200 support (the SoC's device tree, clocks, pinctrl and USB, and
  the Galaxy S22+ board the S22 Ultra's, and so this tree's, board derives from).
* Samsung's GPL kernel source for its Exynos 2200 phones (s5e9925), as LineageOS publishes it: the
  DSIM register layout, the panel's brightness sequence and table, the PCIe values for the Qualcomm
  endpoint, and on the `wip/*` branches the sequences, registers and interfaces the drivers follow.
* Cirrus Logic's CS40L26 driver as Samsung ships it, which `cs40l26-rom` and `cs40l26-vibra` follow.

Licence
=======

GPL-2.0, as the Linux kernel: see [COPYING](COPYING). Each file carries its own SPDX line.
