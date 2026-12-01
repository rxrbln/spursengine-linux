/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Freestanding SPU start: stack at the top of the local store, call
 * main, stop with code 0x2000 (libspe's convention for a main return).
 *
 * Copyright (C) 2026 René Rebe <rene@exactco.de>
 */
	.section .text.start, "ax"
	.global _start
_start:
	ila	$1, 0x3fff0		/* stack pointer */
	il	$2, 0
	stqd	$2, 0($1)		/* back chain 0 */
	brsl	$0, main
	stop	0x2000
