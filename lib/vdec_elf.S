/* SPDX-License-Identifier: GPL-2.0 */
/* the SPU decoder control program, embedded in libspurs */
	.section .rodata
	.balign 128
	.global spurs_vdec_elf, spurs_vdec_elf_end
spurs_vdec_elf:
	.incbin VDEC_ELF
spurs_vdec_elf_end:
	.section .note.GNU-stack, "", %progbits
