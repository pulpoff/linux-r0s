Linux 7.3 for the Samsung Galaxy S22 (r0s, SM-S901B)
====================================================

Mainline Linux for the Samsung Galaxy S22 (SM-S901B, codename r0s, Exynos 2200), the kernel of the
phone's [VibeOS](https://vibeos.top) port. It is JeyKul's [s22u-mainline](https://github.com/JeyKul/s22u-mainline),
the Exynos 2200 work for the Galaxy S22 Ultra (b0s), with a board for the S22. The phone boots VibeOS
from its own storage on all 8 cores at the stock clocks, reads its battery and charges, and runs
GNOME on its touchscreen, composited on its Xclipse 920 GPU, with panel brightness and Wi-Fi.
Bluetooth, sound, the modem and suspend are not done yet.

The tree is mainline **v7.3** (one snapshot commit) plus JeyKul's commits and the S22 changes below,
each its own commit on `main`.

Releases
========

None yet. `main` is the development kernel the phone runs (7.3.0-b0s+, build #13) with the
brightness driver and Wi-Fi added.

What works
==========

| Part | State |
| --- | --- |
| Boot | BOOT holds uniLoader, this kernel and its initramfs. S-Boot starts uniLoader, which hands the kernel this tree's DT (S-Boot never sees it). The root file system is VibeOS's rootfs image on the userdata partition, loop-mounted by the initramfs. A panic or an oops reboots the phone (`panic=` and `oops=panic` on the command line), and early in the boot the initramfs sets the reboot reason to recovery, so such a reboot lands in TWRP; the reason is set back to normal once the system is up |
| CPUs | all 8 cores (4 Cortex-A510, 3 Cortex-A710, 1 Cortex-X2), frequency scaling (schedutil) through the ACPM firmware up to the stock maxima: 1.824 GHz on the A510s, 2.52 GHz on the A710s and 2.8 GHz on the X2 |
| RAM | all 8 GB, about 7.0 GB usable after the firmware's carve-outs. The hypervisor's early memory at the top of RAM is reserved, so no `mem=` cap is needed |
| Storage | UFS through the Exynos 2200 UFS host and PHY (HS-G4, two lanes); VibeOS boots from it |
| USB | device mode (dwc3, high speed): NCM networking and an ACM serial console |
| Touchscreen | the STM FTS2BA61Y on SPI2 (stm-fts-spi): it drives GNOME |
| Charging | the MAX77705 charger and its fuel gauge: battery level, voltage, current and the charging state read, and the phone charges. The DT's limits are at or below stock's (4.4 V float, stock 4.42 V; 3.15 A fast charge, as stock). The DT's battery capacity is still the S22 Ultra's 5000 mAh (the S22 has 3700 mAh) |
| PMIC | the S2MPS25 through ACPM: the power and volume-down keys and the RTC; the S2MPS26's GPIOs switch the Wi-Fi |
| Temperatures | the three CPU clusters through ACPM's TMU, and the battery, charger and USB thermistors through the PMIC's ADC, as thermal zones |
| Reboot | normal and into recovery (TWRP) through the PMU's reboot-reason register (PANIC_INFORM, as stock's sec-reboot writes it). No other reasons are mapped, so nothing lands the phone in download mode |
| Kernel log | pstore/ramoops: the kernel log of a boot survives the reboot after it |
| Display | simpledrm on the framebuffer S-Boot leaves running: 1080x2340, GNOME at 300 % (VibeOS sets the scale in monitors.xml) |
| Brightness | the panel's DCS 51h through the DSI link S-Boot left running, with nothing re-initialised (`exynos2200_dcs_bl`): 256 steps (Samsung's table, 2 to 500 nits), read back from the panel as sent, a raw backlight that GNOME's sliders drive. Verified with the driver as a module; `r0s/kernel.config` builds it in, bound to its DT node |
| GPU | Xclipse 920 through amdgpu as an emulated PCI device (JeyKul's work), with its firmware read at runtime from the phone's own vendor_boot partition. The ring and IB tests pass, RADV reports Vulkan 1.4, and GNOME Shell composites on radeonsi through a patched Mesa (JeyKul's Xclipse patch, not in this repository), scanning out through simpledrm. VibeOS's userspace brings the GPU up at boot: power and firmware through the G3D driver, then amdgpu, a module |
| Wi-Fi | QCA6490 (WCN6855 hw2.1) on PCIe channel 0 at gen1 x1 through ath11k, with the phone's own Android firmware read at runtime from its vendor partition. The board file is picked by Samsung's cnss2 rule (`bdwlang.elf` on this phone); the firmware crashes if ath11k_pci is unloaded, so it isn't. It scans and connects on 5 GHz. VibeOS's userspace brings it up at boot, after the desktop, and NetworkManager connects with the phone's own MAC from its efs partition. Verified with the same DT nodes as an overlay |

Not yet
=======

Bluetooth: the rampatch now downloads at 115200; the post-download checks and the 3.2 Mbaud switch
are being fixed; its DT node is not in this tree yet. Sound is in progress outside this tree: the AUD
power domain comes up with stock's sequence and both CS35L41 amps probe, but the ABOX playback DMA
doesn't run yet. The modem, the Shannon S5000AP inside the SoC: a port of the Galaxy S10e's driver
builds and is being tested; it is not in this tree yet. Suspend and sleep. A native DECON/DSIM KMS: without it there is no vblank, and every frame
is a CPU copy into the framebuffer. Also not done: the sensors and the light sensor, the cameras,
the fingerprint reader, NFC, haptics, the watchdog, USB host mode and USB PD, and GNSS.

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
* `arm64: dts: exynos: exynos2200-r0s`: the S22's board: the simple-framebuffer, the 8 GiB and the
  hypervisor's early memory, ramoops, USB device mode, the stock CPU maxima, the touchscreen, the
  reboot reasons, the DCS backlight node and the Wi-Fi channel.
* `r0s/kernel.config`: the configuration.

Building
========

    mkdir -p out && cp r0s/kernel.config out/.config
    make ARCH=arm64 CROSS_COMPILE=aarch64-linux-gnu- O=out olddefconfig
    make ARCH=arm64 CROSS_COMPILE=aarch64-linux-gnu- O=out -j$(nproc) Image modules exynos/exynos2200-r0s.dtb

The configuration was made with Debian trixie's `aarch64-linux-gnu-gcc` 14.2.0-19. Its `LOCALVERSION`
is `-b0s`, as in JeyKul's tree, so the kernel release is `7.3.0-b0s+`.

The command line needs `arm64.nomte arm64.nosve arm64.nompam`: Samsung's hypervisor traps the MTE,
SVE and MPAM registers, and without them the boot hangs silently in CPU feature detection (JeyKul's
finding on the S22 Ultra). VibeOS's command line also has `clk_ignore_unused pd_ignore_unused`, so
the clocks and power domains S-Boot left on stay on.

Flashing needs a bootloader that accepts the image; TWRP is used to flash it, and stays as the way
back. The boot chain (uniLoader, the initramfs and the boot image tools) is not in this repository.

Firmware
--------

No vendor firmware is in this repository. The GPU's firmware is read at runtime from the phone's own
vendor_boot partition, and the Wi-Fi's from its own vendor partition, into a tmpfs.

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
* Samsung's GPL kernel source for its Exynos 2200 phones (s5e9925): the DSIM register layout, the
  panel's brightness sequence and table, and the PCIe values for the Qualcomm endpoint.

Licence
=======

GPL-2.0, as the Linux kernel: see [COPYING](COPYING). Each file carries its own SPDX line.
