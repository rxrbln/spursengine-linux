/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Start of programs whose .bss reaches into the runtime loader's local
 * store (0x3c040 up): the loader clears up to 0x3c000 (elf-trim), this the
 * rest, then newlib's _start with the arguments in r3..r6.
 *
 * Copyright © 2026, René Rebe <rene@exactco.de>
 */
	.text
	.global	clear_start
clear_start:
	ila	$10, 0x3c000
	ila	$11, _end + 15
	il	$12, 0
1:	stqd	$12, 0($10)
	ai	$10, $10, 16
	clgt	$13, $11, $10
	brnz	$13, 1b
	br	_start
