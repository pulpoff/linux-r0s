/* SPDX-License-Identifier: GPL-2.0 */
/* DTB for booting the Galaxy S22 Ultra straight from S-Boot (see head.S). */
	.section .rodata, "a"
	.balign	4096
	.globl	__b0s_dtb
__b0s_dtb:
	.incbin	CONFIG_ARM64_B0S_DTB
