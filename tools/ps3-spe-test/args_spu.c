// SPDX-License-Identifier: GPL-2.0
/*
 * Ends with 0 if the start arguments arrived, 1 if not (ls-limit).
 *
 * Copyright © 2026, René Rebe <rene@exactco.de>
 */
int main(unsigned long long spe, unsigned long long argp, unsigned long long envp)
{
	return !(spe == 1 && argp == 0x12345678 && envp == 0x9abcdef0u);
}
