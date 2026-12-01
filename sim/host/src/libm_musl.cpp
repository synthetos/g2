// SPDX-License-Identifier: MIT AND SunPro
/*
 * libm_musl.cpp - float math adapted from the Rust libm crate, version 0.2.16,
 * itself derived from musl and FreeBSD. See ../../docs/math-provenance.md for
 * per-function origins and differences from musl v1.2.5. The crate as a whole
 * is offered under MIT; the Sun-derived functions also retain Sun's notice.
 *
 * Copyright (c) 2018 Jorge Aparicio
 * Copyright © 2005-2020 Rich Felker, et al.
 * 
 * Permission is hereby granted, free of charge, to any person obtaining
 * a copy of this software and associated documentation files (the
 * "Software"), to deal in the Software without restriction, including
 * without limitation the rights to use, copy, modify, merge, publish,
 * distribute, sublicense, and/or sell copies of the Software, and to
 * permit persons to whom the Software is furnished to do so, subject to
 * the following conditions:
 * 
 * The above copyright notice and this permission notice shall be
 * included in all copies or substantial portions of the Software.
 * 
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND,
 * EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF
 * MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT.
 * IN NO EVENT SHALL THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY
 * CLAIM, DAMAGES OR OTHER LIABILITY, WHETHER IN AN ACTION OF CONTRACT,
 * TORT OR OTHERWISE, ARISING FROM, OUT OF OR IN CONNECTION WITH THE
 * SOFTWARE OR THE USE OR OTHER DEALINGS IN THE SOFTWARE.
 *
 * Copyright (C) 1993 by Sun Microsystems, Inc. All rights reserved.
 * Developed at SunPro, a Sun Microsystems, Inc. business.
 * Permission to use, copy, modify, and distribute this software is freely
 * granted, provided that this notice is preserved.
 *
 * Conversion to float by Ian Lance Taylor, Cygnus Support, ian@cygnus.com.
 * cbrtf, sincosf and their kernels/reduction: optimized by Bruce D. Evans;
 * cbrtf, k_cosf and rem_pio2f also credit his debugging.
 * hypotf is musl MIT code, without a Sun notice in its source.
 *
 * These algorithms stabilize recorded values for the supported host build.
 * Large sincosf arguments still use host libm; floating-point exception flags
 * and non-default rounding modes are not emulated. No board equivalence is
 * implied. sqrtf, round and ceil remain host functions.
 */
// New adaptation work:
// Copyright (c) 2026 Riley Porter

#include <cmath>
#include <cstdint>
#include <cstring>

namespace {
uint32_t bits(float f) {
    uint32_t u;
    memcpy(&u, &f, 4);
    return u;
}
float from_bits(uint32_t u) {
    float f;
    memcpy(&f, &u, 4);
    return f;
}

// libm src/math/atanf.rs; musl src/math/atanf.c; FreeBSD s_atanf.c (SunPro).
float musl_atanf(float x) {
    static const float atan_hi[4] = {4.6364760399e-01f, 7.8539812565e-01f, 9.8279368877e-01f, 1.5707962513e+00f};
    static const float atan_lo[4] = {5.0121582440e-09f, 3.7748947079e-08f, 3.4473217170e-08f, 7.5497894159e-08f};
    static const float a_t[5] = {3.3333328366e-01f, -1.9999158382e-01f, 1.4253635705e-01f, -1.0648017377e-01f,
                                 6.1687607318e-02f};
    uint32_t ix = bits(x);
    const bool sign = (ix >> 31) != 0;
    ix &= 0x7fffffff;
    if (ix >= 0x4c800000) {
        if (std::isnan(x)) { return x; }
        float z = atan_hi[3] + from_bits(0x03800000);
        return sign ? -z : z;
    }
    int id;
    if (ix < 0x3ee00000) {
        if (ix < 0x39800000) { return x; }
        id = -1;
    } else {
        x = std::fabs(x);
        if (ix < 0x3f980000) {
            if (ix < 0x3f300000) {
                x = (2.0f * x - 1.0f) / (2.0f + x);
                id = 0;
            } else {
                x = (x - 1.0f) / (x + 1.0f);
                id = 1;
            }
        } else if (ix < 0x401c0000) {
            x = (x - 1.5f) / (1.0f + 1.5f * x);
            id = 2;
        } else {
            x = -1.0f / x;
            id = 3;
        }
    }
    float z = x * x;
    float w = z * z;
    float s1 = z * (a_t[0] + w * (a_t[2] + w * a_t[4]));
    float s2 = w * (a_t[1] + w * a_t[3]);
    if (id < 0) { return x - x * (s1 + s2); }
    z = atan_hi[id] - ((x * (s1 + s2) - atan_lo[id]) - x);
    return sign ? -z : z;
}
}  // namespace

// libm src/math/cbrtf.rs; musl src/math/cbrtf.c; FreeBSD s_cbrtf.c (SunPro).
extern "C" float __wrap_cbrtf(float x) {
    const uint32_t B1 = 709958130, B2 = 642849266;
    uint32_t ui = bits(x);
    uint32_t hx = ui & 0x7fffffff;
    if (hx >= 0x7f800000) { return x + x; }
    if (hx < 0x00800000) {
        if (hx == 0) { return x; }
        ui = bits(x * from_bits(0x4b800000));
        hx = ui & 0x7fffffff;
        hx = hx / 3 + B2;
    } else {
        hx = hx / 3 + B1;
    }
    ui &= 0x80000000;
    ui |= hx;
    double t = (double)from_bits(ui);
    double r = t * t * t;
    t = t * ((double)x + (double)x + r) / ((double)x + r + r);
    r = t * t * t;
    t = t * ((double)x + (double)x + r) / ((double)x + r + r);
    return (float)t;
}

// libm src/math/hypotf.rs; musl src/math/hypotf.c (MIT).
extern "C" float __wrap_hypotf(float x, float y) {
    uint32_t uxi = bits(x) & 0x7fffffff, uyi = bits(y) & 0x7fffffff;
    if (uxi < uyi) {
        uint32_t t = uxi;
        uxi = uyi;
        uyi = t;
    }
    x = from_bits(uxi);
    y = from_bits(uyi);
    if (uyi == 0xffu << 23) { return y; }
    if (uxi >= 0xffu << 23 || uyi == 0 || uxi - uyi >= 25u << 23) { return x + y; }
    float z = 1.0f;
    if (uxi >= (0x7fu + 60) << 23) {
        z = from_bits(0x6c800000);
        x *= from_bits(0x12800000);
        y *= from_bits(0x12800000);
    } else if (uyi < (0x7fu - 60) << 23) {
        z = from_bits(0x12800000);
        x *= from_bits(0x6c800000);
        y *= from_bits(0x6c800000);
    }
    return z * std::sqrt((float)((double)x * (double)x + (double)y * (double)y));
}

// libm src/math/atan2f.rs; musl src/math/atan2f.c; FreeBSD e_atan2f.c (SunPro).
extern "C" float __wrap_atan2f(float y, float x) {
    const float PI = 3.1415927410e+00f, PI_LO = -8.7422776573e-08f;
    if (std::isnan(x) || std::isnan(y)) { return x + y; }
    uint32_t ix = bits(x), iy = bits(y);
    if (ix == 0x3f800000) { return musl_atanf(y); }
    const uint32_t m = ((iy >> 31) & 1) | ((ix >> 30) & 2);
    ix &= 0x7fffffff;
    iy &= 0x7fffffff;
    if (iy == 0) { return (m <= 1) ? y : (m == 2 ? PI : -PI); }
    if (ix == 0) { return (m & 1) ? -PI / 2.0f : PI / 2.0f; }
    if (ix == 0x7f800000) {
        if (iy == 0x7f800000) {
            const float v[4] = {PI / 4.0f, -PI / 4.0f, 3.0f * PI / 4.0f, -3.0f * PI / 4.0f};
            return v[m];
        }
        const float v[4] = {0.0f, -0.0f, PI, -PI};
        return v[m];
    }
    if ((ix + (26u << 23) < iy) || (iy == 0x7f800000)) { return (m & 1) ? -PI / 2.0f : PI / 2.0f; }
    float z = ((m & 2) && (iy + (26u << 23) < ix)) ? 0.0f : musl_atanf(std::fabs(y / x));
    switch (m) {
        case 0: return z;
        case 1: return -z;
        case 2: return PI - (z - PI_LO);
        default: return (z - PI_LO) - PI;
    }
}

// sincosf: libm 0.2.16 src/math/sincosf.rs, k_sinf.rs, k_cosf.rs, rem_pio2f.rs (FreeBSD s_sinf.c, k_sinf.c,
// k_cosf.c, e_rem_pio2f.c). gcc merges sinf(x) and cosf(x) of the same x into one sincosf call (plan_arc.cpp).
// Arguments beyond 2^28*pi/2 need the large reduction (rem_pio2_large), which arcs never reach: those go to
// the host's sincosf.
namespace {
float k_sinf(double x) {
    const double S1 = -0.166666666416265235595, S2 = 0.0083333293858894631756, S3 = -0.000198393348360966317347,
                 S4 = 0.0000027183114939898219064;
    const double z = x * x, w = z * z, r = S3 + z * S4, s = z * x;
    return (float)((x + s * (S1 + z * S2)) + s * w * r);
}
float k_cosf(double x) {
    const double C0 = -0.499999997251031003120, C1 = 0.0416666233237390631894, C2 = -0.00138867637746099294692,
                 C3 = 0.0000243904487962774090654;
    const double z = x * x, w = z * z, r = C2 + z * C3;
    return (float)(((1.0 + z * C0) + w * C1) + (w * z) * r);
}
const double PI_2 = 0.5 * 3.1415926535897931160E+00;
const double S1PIO2 = 1.0 * PI_2, S2PIO2 = 2.0 * PI_2, S3PIO2 = 3.0 * PI_2, S4PIO2 = 4.0 * PI_2;
}  // namespace

extern "C" void __real_sincosf(float x, float *s, float *c);
extern "C" void __wrap_sincosf(float x, float *sp, float *cp) {
    uint32_t ix = bits(x);
    const bool sign = (ix >> 31) != 0;
    ix &= 0x7fffffff;
    const double xd = x;
    float s, c;
    if (ix <= 0x3f490fda) {  // |x| ~<= pi/4
        if (ix < 0x39800000) { s = x; c = 1.0f; }  // |x| < 2**-12
        else { s = k_sinf(xd); c = k_cosf(xd); }
    } else if (ix <= 0x407b53d1) {  // |x| ~<= 5*pi/4
        if (ix <= 0x4016cbe3) {     // |x| ~<= 3pi/4
            if (sign) { s = -k_cosf(xd + S1PIO2); c = k_sinf(xd + S1PIO2); }
            else { s = k_cosf(S1PIO2 - xd); c = k_sinf(S1PIO2 - xd); }
        } else if (sign) { s = -k_sinf(xd + S2PIO2); c = -k_cosf(xd + S2PIO2); }
        else { s = -k_sinf(xd - S2PIO2); c = -k_cosf(xd - S2PIO2); }
    } else if (ix <= 0x40e231d5) {  // |x| ~<= 9*pi/4
        if (ix <= 0x40afeddf) {     // |x| ~<= 7*pi/4
            if (sign) { s = k_cosf(xd + S3PIO2); c = -k_sinf(xd + S3PIO2); }
            else { s = -k_cosf(xd - S3PIO2); c = k_sinf(xd - S3PIO2); }
        } else if (sign) { s = k_sinf(xd + S4PIO2); c = k_cosf(xd + S4PIO2); }
        else { s = k_sinf(xd - S4PIO2); c = k_cosf(xd - S4PIO2); }
    } else if (ix >= 0x7f800000) {  // sin(Inf or NaN) is NaN
        s = c = x - x;
    } else if (ix < 0x4dc90fdb) {  // |x| ~< 2^28*(pi/2): medium size reduction
        const double TOINT = 1.5 / 2.220446049250313080847e-16, INV_PIO2 = 6.36619772367581382433e-01,
                     PIO2_1 = 1.57079631090164184570e+00, PIO2_1T = 1.58932547735281966916e-08;
        const double f_n = (xd * INV_PIO2 + TOINT) - TOINT;
        const int n = (int)f_n;
        const double y = xd - f_n * PIO2_1 - f_n * PIO2_1T;
        const float ks = k_sinf(y), kc = k_cosf(y);
        switch (n & 3) {
        case 0: s = ks; c = kc; break;
        case 1: s = kc; c = -ks; break;
        case 2: s = -ks; c = -kc; break;
        default: s = -kc; c = ks; break;
        }
    } else {
        __real_sincosf(x, sp, cp);
        return;
    }
    *sp = s;
    *cp = c;
}

// Compilers need not combine the two calls into sincosf (notably at -O0 and on ARM).
extern "C" float __wrap_sinf(float x) {
    float s, c;
    __wrap_sincosf(x, &s, &c);
    return s;
}
extern "C" float __wrap_cosf(float x) {
    float s, c;
    __wrap_sincosf(x, &s, &c);
    return c;
}
