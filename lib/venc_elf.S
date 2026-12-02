/* SPDX-License-Identifier: GPL-2.0 */
/* the SPU encoder control program, embedded in libspurs */
/* Copyright © 2026, René Rebe <rene@exactco.de> */
	.section .rodata
	.balign 128
	.global spurs_venc_elf, spurs_venc_elf_end
spurs_venc_elf:
	.incbin VENC_ELF
spurs_venc_elf_end:
	.section .note.GNU-stack, "", %progbits
