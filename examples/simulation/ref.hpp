/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Plain C++ float loops for one x86 core, the speed comparison
 * (compiled with REFFLAGS, see the Makefile).
 *
 * Copyright © 2026, René Rebe <rene@exactco.de>
 */
#ifndef REF_HPP
#define REF_HPP

#include <cstddef>
#include <cstdint>

/* accelerations of all particles, separate coordinate arrays */
void ref_forces(size_t n, const float *x, const float *y, const float *z, const float *m, float eps2,
		float *ax, float *ay, float *az);

/* one D2Q9 step of f (9 planes of stride floats per row, deviations from the weights) into g */
void ref_lbm(size_t nx, size_t ny, size_t stride, const float *f, float *g, const uint32_t *solid, float omega,
	     float gx, float gy);

#endif
