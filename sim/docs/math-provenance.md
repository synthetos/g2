<!-- SPDX-License-Identifier: GPL-2.0-only -->
<!-- Copyright (c) 2026 Riley Porter -->

# Float math sources

`host/src/libm_musl.cpp` was adapted from the public Rust libm crate, version
0.2.16, rather than copied directly from musl C. The comparison below uses
[musl v1.2.5](https://git.musl-libc.org/cgit/musl/tree/src/math?h=v1.2.5)
and the published [libm 0.2.16 source](https://docs.rs/crate/libm/0.2.16/source/).
The C++ wrappers retain their existing arithmetic.

The crate's [LICENSE.txt](https://docs.rs/crate/libm/0.2.16/source/LICENSE.txt)
offers the library **as a whole under MIT**; its separate contributor paragraph
permits MIT or Apache-2.0 contributions. This adaptation uses the MIT grant.
The [musl COPYRIGHT](https://git.musl-libc.org/cgit/musl/tree/COPYRIGHT?h=v1.2.5)
is MIT with third-party notices identified in the source files. Sun-derived
functions retain the Sun permission notice, identified by SPDX as `SunPro`.
The combined file therefore uses `MIT AND SunPro`, retains Jorge Aparicio's
2018 and Rich Felker et al.'s 2005–2020 notices and the full MIT permission and
warranty text, and retains the Sun copyright, permission and conversion credits.
`hypotf.c` has no Sun notice; it is covered by musl's MIT licence.

| C++ function | libm `src/math/` source | musl `src/math/` source | Earlier source named by musl |
| --- | --- | --- | --- |
| `musl_atanf` | `atanf.rs` | `atanf.c` | FreeBSD `s_atanf.c`, Sun |
| `__wrap_atan2f` | `atan2f.rs` | `atan2f.c` | FreeBSD `e_atan2f.c`, Sun |
| `__wrap_cbrtf` | `cbrtf.rs` | `cbrtf.c` | FreeBSD `s_cbrtf.c`, Sun |
| `__wrap_hypotf` | `hypotf.rs` | `hypotf.c` | musl, MIT |
| `__wrap_sincosf` | `sincosf.rs` | `sincosf.c` | FreeBSD `s_sinf.c`, Sun |
| `k_sinf` | `k_sinf.rs` | `__sindf.c` | FreeBSD `k_sinf.c`, Sun |
| `k_cosf` | `k_cosf.rs` | `__cosdf.c` | FreeBSD `k_cosf.c`, Sun |
| Inlined medium argument reduction | `rem_pio2f.rs` | `__rem_pio2f.c` | FreeBSD `e_rem_pio2f.c`, Sun |
| `bits`, `from_bits`, `__wrap_sinf`, `__wrap_cosf` | C++ integration helpers | No direct C function copied | Bit conversion and wrapper dispatch |

## Comparison with musl v1.2.5

All polynomial coefficients, thresholds, scale factors and quadrant constants
match the cited C sources. The adaptation renames variables, uses `memcpy` bit
conversions instead of C union access or `GET_FLOAT_WORD`, uses C++ `std::fabs`
and `std::isnan`, and spells float constants and conversions explicitly.
`float`/`double` replace `float_t`/`double_t`: the simulator's SSE2 build avoids
x87 excess precision. These choices do not promise equivalent evaluation under
arbitrary compiler options or floating-point rounding modes.

- **atanf:** the same range reductions and polynomial evaluation order. The
  `2^-120` addend is supplied by its float bits. The subnormal `FORCE_EVAL(x*x)`
  is omitted, so underflow exception signalling is not preserved.
- **atan2f:** the same special cases, exponent-distance checks and final
  quadrant formula. Switches for zero and infinite inputs become conditional
  expressions or four-entry arrays. Signed zero is retained in those arrays.
- **cbrtf:** the same bit approximation and two double-precision Newton steps.
  `2^24` is supplied by bits; casts make each promotion and final float rounding
  explicit. No algorithmic branch or arithmetic-order change was found.
- **hypotf:** the same magnitude sorting, early returns and `2^90` / `2^-90`
  scaling, expressed through float bits. The double sum is explicitly cast to
  float before C++'s float `std::sqrt` overload; musl implicitly converts that
  sum at the `sqrtf` call. No algorithmic branch change was found.
- **sincosf:** the same small-argument branches and quadrant formulas. Results
  are assigned through local variables before the output pointers. Tiny-input
  `FORCE_EVAL` operations are omitted, so inexact/underflow signalling differs.
  General reduction is inlined only for medium arguments; larger finite inputs
  call the host's real `sincosf` instead of musl's `__rem_pio2_large`.
- **sine/cosine kernels:** the same double coefficients, grouping and final
  float conversion; no arithmetic difference was found.
- **medium reduction:** follows libm's round-to-nearest assumption and fixed
  double `TOINT`. Unlike musl v1.2.5, it has no corrections when the remainder
  lies outside plus/minus pi/4 under directed rounding. It also omits musl's
  `FLT_EVAL_METHOD` choice of long-double epsilon and libm's optional x87
  force-store. Those paths are not used by the supported SSE2 build.
- **sinf/cosf wrappers:** delegate to the combined wrapper, returning one
  component. They are integration glue, not copies of musl's standalone
  `sinf.c` or `cosf.c`.

This is value-oriented math for the simulator, not a complete libm replacement.
It does not reproduce errno, exception flags, all rounding modes, or a board's
newlib implementation. In particular the host fallback for very large angles
prevents a claim of host-independent results for every possible float input.
