// SPDX-License-Identifier: MPL-2.0
// SPDX-FileCopyrightText: 2026 Alfred Wanga

#pragma once

// FFT Engine — OFDM FFT/IFFT processing
//
// AXI4-S Interface Contract:
//   Input:  TDATA=cf32 (or ci16 fixed-point), TVALID, TREADY, TLAST(symbol boundary)
//   Output: TDATA=cf32 (or ci16 fixed-point), TVALID, TREADY, TLAST(symbol boundary)
//   Latency: 1 symbol (FFT_SIZE samples buffered before output)
//
// Supports:
//   - 8192, 16384, 32768 point transforms (ATSC 3.0 data symbols)
//   - 2048 point transform (A/321 bootstrap)
//   - Float mode: FFTW3 with wisdom caching when available at build time,
//     otherwise built-in radix-2 Cooley-Tukey (ATSC3_USE_FFTW=OFF forces it)
//   - Fixed-point mode: Q1.15 radix-2 Cooley-Tukey

#include "types.h"

#include <complex>
#include <cstddef>
#include <memory>
#include <string>

namespace atsc3 {
namespace ofdm {

// Supported FFT sizes
enum class FftSize : size_t {
    k2K = 2048,  // Bootstrap (A/321)
    k4K = 4096,
    k8K = 8192,    // Data symbol
    k16K = 16384,  // Data symbol
    k32K = 32768   // Data symbol
};

// FFT direction
enum class FftDirection {
    kForward,  // Time -> Frequency (DFT)
    kInverse   // Frequency -> Time (IDFT)
};

// FFT Engine configuration
struct FftConfig {
    FftSize size = FftSize::k8K;
    FftDirection direction = FftDirection::kForward;

    // FFTW wisdom file path (empty = no persistence)
    // Wisdom speeds up subsequent FFT plan creation
    std::string wisdom_path;

    // Use patient planning (slower startup, faster execution)
    // Recommended for production, disable for quick testing
    bool use_patient_plan = false;

    // Normalize output by 1/N for inverse FFT
    bool normalize_inverse = true;

    // Forward only: emit bins in DC-centred order, out[i] = X((i + N/2)
    // mod N), so frequency rises monotonically through the output. OFDM
    // carrier k of a symbol with NoC carriers is then at bin
    // config::first_carrier_bin(N, NoC) + k (A/322 Section 8.3: carrier k
    // sits at k - (NoC - 1)/2 carrier spacings from the centre). False
    // keeps the natural order (DC at bin 0), as the bootstrap decoder uses.
    bool dc_centered = false;
};

// FFT Engine interface
//
// Usage:
//   FftConfig config;
//   config.size = FftSize::k8K;
//   auto fft = FftEngine::create(config);
//
//   // Process one symbol
//   std::vector<sample_t> in(8192), out(8192);
//   fft->process(in.data(), out.data());
//
class FftEngine {
public:
    virtual ~FftEngine() = default;

    // Factory method - creates appropriate implementation based on build
    // config. Throws std::invalid_argument for dc_centered with an inverse
    // transform.
    static std::unique_ptr<FftEngine> create(const FftConfig& config);

    // Process one FFT/IFFT
    // in: input samples (size = fft_size)
    // out: output samples (size = fft_size)
    // Input and output buffers must not overlap
    virtual void process(const sample_t* in, sample_t* out) = 0;

#ifdef ATSC3_FIXED_POINT
    // Process with float interface (convenience for non-fixed-point paths)
    // Only needed in fixed-point mode since sample_t != std::complex<float>
    virtual void process(const std::complex<float>* in, std::complex<float>* out) = 0;
#endif

    // Get FFT size
    virtual size_t get_size() const = 0;

    // Get direction
    virtual FftDirection get_direction() const = 0;

    // Check if using FFTW backend (float build that found FFTW3)
    virtual bool is_fftw_backend() const = 0;

protected:
    FftEngine() = default;
};

// Forward FFT of one received OFDM symbol (fft.get_size() samples) into
// out. Under ATSC3_FIXED_POINT the forward transform is unnormalized and
// saturates its Q1.15 output, so the symbol is first shifted right by
// ceil((log2 N + 5) / 2) bits (9 at 8K, 10 at 16K and 32K) into scratch
// (N samples): input RMS up to 0.5 of full scale then leaves the bins' RMS
// at least 21 dB below full scale. The shift costs input resolution: at
// -20 dBFS input the quantization SNR is about 27 dB (8K) or 21 dB
// (16K/32K); the 2026-12-13 captures run at -5 dBFS (36-42 dB). The float
// build transforms in directly and ignores scratch.
void transform_symbol(FftEngine& fft, const sample_t* in, sample_t* out, sample_t* scratch);

// Load FFTW wisdom from file
// Returns true if wisdom was loaded successfully; always false without the
// FFTW backend
bool load_fftw_wisdom(const std::string& path);

// Save FFTW wisdom to file
// Returns true if wisdom was saved successfully; always false without the
// FFTW backend
bool save_fftw_wisdom(const std::string& path);

}  // namespace ofdm
}  // namespace atsc3
