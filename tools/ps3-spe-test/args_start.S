/* SPDX-License-Identifier: GPL-2.0 */
/*
 * As spu/spu_start.S, the return value in the stop code.
 *
 * Copyright © 2026, René Rebe <rene@exactco.de>
 */
	.section .text.start, "ax"
	.global _start
_start:
	ila	$1, 0x3fff0
	il	$2, 0
	stqd	$2, 0($1)
	brsl	$0, main
	brnz	$3, 1f
	stop	0x2000
1:	stop	0x2001
