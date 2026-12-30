// g2o - General Graph Optimization
// Copyright (C) 2026 R. Kuemmerle, G. Grisetti, W. Burgard
// All rights reserved.
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are
// met:
//
// * Redistributions of source code must retain the above copyright notice,
//   this list of conditions and the following disclaimer.
// * Redistributions in binary form must reproduce the above copyright
//   notice, this list of conditions and the following disclaimer in the
//   documentation and/or other materials provided with the distribution.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS
// IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED
// TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A
// PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT
// HOLDER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL,
// SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED
// TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR
// PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF
// LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING
// NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS
// SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.

#ifndef G2O_BLOCK_CHOLESKY_KERNELS_H
#define G2O_BLOCK_CHOLESKY_KERNELS_H

#include <cstddef>

// The AVX2 kernel is compiled regardless of the flags of the translation unit
// and selected at runtime. MinGW's GCC does not align the stack for AVX.
#if (defined(__x86_64__) || defined(_M_X64)) && !defined(_M_ARM64EC) && \
    !(defined(__MINGW32__) && !defined(__clang__)) &&                   \
    (defined(__GNUC__) || defined(__clang__) || defined(_MSC_VER))
#define G2O_BLOCK_CHOLESKY_AVX2
#endif

#ifdef G2O_BLOCK_CHOLESKY_AVX2
#include "immintrin.h"
#ifdef _MSC_VER
#include "intrin.h"
#endif
#endif

// clang-cl does not define __GNUC__
#if defined(__GNUC__) || defined(__clang__)
#define G2O_TARGET_AVX2 __attribute__((target("avx2,fma")))
#define G2O_UNROLL_6 _Pragma("GCC unroll 6")
#else
#define G2O_TARGET_AVX2
#define G2O_UNROLL_6
#endif

namespace g2o::internal {

#ifdef G2O_BLOCK_CHOLESKY_AVX2

//! whether the CPU and the operating system support AVX2 and FMA
#if defined(_MSC_VER) && defined(__clang__)
__attribute__((target("xsave")))
#endif
inline bool cpuSupportsAvx2Fma() {
#ifdef _MSC_VER
  int info[4];
  __cpuid(info, 0);
  if (info[0] < 7) return false;
  __cpuid(info, 1);
  constexpr int kRequired = (1 << 12) |  // FMA
                            (1 << 27) |  // OSXSAVE
                            (1 << 28);   // AVX
  if ((info[2] & kRequired) != kRequired) return false;
  if ((_xgetbv(0) & 6) != 6) return false;  // the OS saves the ymm registers
  __cpuidex(info, 7, 0);
  return (info[1] & (1 << 5)) != 0;  // AVX2
#else
  __builtin_cpu_init();
  return __builtin_cpu_supports("avx2") && __builtin_cpu_supports("fma");
#endif
}

/**
 * work[rows[p]] -= factor[p] x^T for p in [0, n). All blocks are 6x6 matrices
 * in column-major order, the blocks of factor are contiguous. Only call if
 * cpuSupportsAvx2Fma() returns true.
 *
 * A column of the target is held in a ymm register for the rows 0 to 3 and in
 * an xmm register for the rows 4 and 5, which leaves three registers for a
 * column of factor and an entry of x.
 */
G2O_TARGET_AVX2 inline void subtractProducts6x6Avx2(const double* factor,
                                                    const int* rows, int n,
                                                    const double* x,
                                                    double* work) {
  constexpr std::ptrdiff_t kSize = 36;
  for (int p = 0; p < n; ++p) {
    const double* a = factor + (p * kSize);
    double* c = work + (rows[p] * kSize);
    __m256d upper[6];
    __m128d lower[6];
    G2O_UNROLL_6
    for (std::ptrdiff_t j = 0; j < 6; ++j) {
      upper[j] = _mm256_loadu_pd(c + (6 * j));
      lower[j] = _mm_loadu_pd(c + (6 * j) + 4);
    }
    G2O_UNROLL_6
    for (std::ptrdiff_t k = 0; k < 6; ++k) {
      const __m256d columnUpper = _mm256_loadu_pd(a + (6 * k));
      const __m128d columnLower = _mm_loadu_pd(a + (6 * k) + 4);
      G2O_UNROLL_6
      for (std::ptrdiff_t j = 0; j < 6; ++j) {
        const __m256d factorX = _mm256_broadcast_sd(x + (6 * k) + j);
        upper[j] = _mm256_fnmadd_pd(columnUpper, factorX, upper[j]);
        lower[j] = _mm_fnmadd_pd(columnLower, _mm256_castpd256_pd128(factorX),
                                 lower[j]);
      }
    }
    G2O_UNROLL_6
    for (std::ptrdiff_t j = 0; j < 6; ++j) {
      _mm256_storeu_pd(c + (6 * j), upper[j]);
      _mm_storeu_pd(c + (6 * j) + 4, lower[j]);
    }
  }
#if defined(_MSC_VER) && !defined(__clang__)
  // avoids slowing down the SSE code which follows, without /arch:AVX2 do not
  // rely on MSVC for it. The other compilers take care of it on their own.
  _mm256_zeroupper();
#endif
}

#endif  // G2O_BLOCK_CHOLESKY_AVX2

}  // namespace g2o::internal

#undef G2O_TARGET_AVX2
#undef G2O_UNROLL_6

#endif
