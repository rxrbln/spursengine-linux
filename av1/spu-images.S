/* SPDX-License-Identifier: GPL-2.0 */
/*
 * dav1d's SPU programs, built to poll their job rings.
 *
 * Copyright © 2026, René Rebe <rene@exactco.de>
 */
	.section .rodata
	.globl	card_pf_spu, card_pf_spu_end, card_rc_spu, card_rc_spu_end
	.balign	128
card_pf_spu:
	.incbin	"pf_spu"
card_pf_spu_end:
	.balign	128
card_rc_spu:
	.incbin	"rc_spu"
card_rc_spu_end:
	.section .note.GNU-stack, "", @progbits
