// SPDX-License-Identifier: MPL-2.0
// SPDX-FileCopyrightText: 2026 Alfred Wanga
//
// test_iq_replay.cc — IQ capture replay integration test
//
// Tests ATSC 3.0 receiver signal chain components on the IQ fixtures in
// test/captures/: bootstrap detection, decoding, frame sync, frequency
// correction, FFT, and signal quality metrics. Supports captures at any
// sample rate (resamples to 6.144 MS/s for bootstrap processing).
//
// Requires: test/captures/*.sigmf-data files (via git-lfs)

#include "bootstrap_decoder.h"
#include "bootstrap_detector.h"
#include "config_bus.h"
#include "fft_engine.h"
#include "frame_sync.h"
#include "freq_correction.h"
#include "iq_source.h"
#include "iq_source_factory.h"
#include "framing/baseband_packet.h"
#include "framing/frame_receiver.h"
#include "framing/l1_decoder.h"
#include "framing/stream_receiver.h"
#include "line_excisor.h"
#include "resampler.h"

#include <algorithm>
#include <chrono>
#include <complex>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <gtest/gtest.h>
#include <iostream>
#include <map>
#include <string>
#include <vector>

namespace atsc3 {
namespace integration {
namespace {

#ifndef SOURCE_DIR
#define SOURCE_DIR ".."
#endif

const std::string kCapturesDir = std::string(SOURCE_DIR) + "/test/captures";

constexpr size_t kDataFftSize = 8192;

// IQSource::read() always fills std::complex<float> (see iq_source.h) --
// reinterpret_cast-ing a sample_t* buffer to std::complex<float>* and
// passing it straight through only happens to work in the float build,
// where sample_t IS std::complex<float>. In the fixed-point build
// sample_t is std::complex<int16_t> (half the size), so that cast makes
// read() write float-sized samples into an int16-sized buffer -- a 2x
// heap overflow, silent until something downstream corrupts (seen as
// "malloc(): corrupted top size" / SIGSEGV in ctest, not at the call
// site itself). Reading into a same-count std::complex<float> staging
// buffer and converting through the real, shared from_complex_float()
// (types.h) is correct in both builds, and an identity copy in the
// float one.
size_t read_samples(hal::IQSource& source, sample_t* out, size_t n) {
    std::vector<std::complex<float>> staging(n);
    size_t got = source.read(staging.data(), n);
    for (size_t i = 0; i < got; ++i) {
        out[i] = from_complex_float(staging[i]);
    }
    return got;
}

// True if path is an un-fetched git-lfs pointer (a ~130-byte text stub)
// rather than real IQ data. Reading one as samples yields garbage, so
// such captures are skipped with an explicit `git lfs pull` hint instead.
bool is_lfs_pointer(const std::string& path) {
    std::ifstream f(path, std::ios::binary);
    std::string head(40, '\0');
    f.read(&head[0], static_cast<std::streamsize>(head.size()));
    return head.compare(0, 16, "version https://") == 0 &&
           head.find("git-lfs") != std::string::npos;
}

// The captures to replay: every fetched .sigmf-data, by name. With none,
// a single empty entry makes each test skip with a `git lfs pull` hint.
std::vector<std::string> capture_files() {
    namespace fs = std::filesystem;
    std::vector<std::string> files;
    if (fs::is_directory(kCapturesDir)) {
        for (const auto& entry : fs::directory_iterator(kCapturesDir)) {
            if (entry.path().extension() == ".sigmf-data" &&
                !is_lfs_pointer(entry.path().string())) {
                files.push_back(entry.path().string());
            }
        }
    }
    std::sort(files.begin(), files.end());
    if (files.empty()) {
        files.push_back("");
    }
    return files;
}

// A/321 5.4.1 symbol 0 repetition metric at start s, written from the
// C-A-B structure apart from BootstrapDetector: C (the first 520 samples)
// repeats 2048 samples later, and B (the last 504) repeats the 504
// samples before it one subcarrier (1/2048 cycle per sample) higher. Each
// correlation's |P|^2 is normalized by the squared mean energy of its two
// halves; the metric is the product of the two.
double repetition_metric(const std::vector<sample_t>& x, size_t s) {
    constexpr size_t kA = 2048, kC = 520, kB = 504;
    auto m = [&](size_t from, size_t len, size_t lag, bool shifted) {
        std::complex<double> p = 0.0;
        double r = 0.0;
        for (size_t u = from; u < from + len; u++) {
            std::complex<float> fa = to_complex_float(x[u]), fb = to_complex_float(x[u - lag]);
            std::complex<double> a(fa.real(), fa.imag()), b(fb.real(), fb.imag());
            std::complex<double> v = a * std::conj(b);
            if (shifted) {
                v *= std::polar(1.0, -2.0 * M_PI * static_cast<double>(u - s) / kA);
            }
            p += v;
            r += (std::norm(a) + std::norm(b)) / 2.0;
        }
        return r > 0.0 ? std::norm(p) / (r * r) : 0.0;
    };
    return m(s + kA, kC, kA, false) * m(s + kC + kA, kB, kB, true);
}

std::string read_meta(const std::string& capture_file) {
    namespace fs = std::filesystem;
    std::ifstream f(fs::path(capture_file).replace_extension(".sigmf-meta").string());
    return std::string((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
}

// The integers following the first occurrence of key (a JSON number or
// array of numbers), up to count of them; empty if the key is missing.
std::vector<long> meta_integers(const std::string& meta, const std::string& key, size_t count) {
    std::vector<long> out;
    size_t pos = meta.find("\"" + key + "\"");
    if (pos == std::string::npos) {
        return out;
    }
    pos += key.size() + 2;
    while (out.size() < count && pos < meta.size()) {
        if (std::isdigit(static_cast<unsigned char>(meta[pos]))) {
            size_t end = pos;
            out.push_back(std::stol(meta.substr(pos), &end));
            pos += end;
        } else if (meta[pos] == '}') {
            break;
        } else {
            pos++;
        }
    }
    return out;
}

// Parse sample rate from SigMF metadata
double get_sample_rate(const std::string& capture_file) {
    namespace fs = std::filesystem;
    std::string meta_file = fs::path(capture_file).replace_extension(".sigmf-meta").string();

    std::ifstream f(meta_file);
    if (!f.is_open()) {
        return 6.25e6;  // Default
    }

    // Simple JSON parsing for sample_rate
    std::string content((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
    const std::string key = "\"core:sample_rate\"";
    size_t pos = content.find(key);
    if (pos != std::string::npos) {
        pos = content.find(":", pos + key.size());  // not the colon inside the key
        if (pos != std::string::npos) {
            // Skip whitespace and find the number
            pos++;
            while (pos < content.size() && (content[pos] == ' ' || content[pos] == '\t')) {
                pos++;
            }
            // Extract the number (until comma, }, or whitespace)
            size_t end = pos;
            while (end < content.size() &&
                   (std::isdigit(content[end]) || content[end] == '.' || content[end] == 'e' ||
                    content[end] == 'E' || content[end] == '+' || content[end] == '-')) {
                end++;
            }
            if (end > pos) {
                try {
                    return std::stod(content.substr(pos, end - pos));
                } catch (...) {
                    // Fall through to default
                }
            }
        }
    }
    return 6.25e6;
}

// Runs once per capture (capture_files()).
class IqReplayTest : public ::testing::TestWithParam<std::string> {
protected:
    void SetUp() override {
        capture_file_ = GetParam();
        if (capture_file_.empty()) {
            GTEST_SKIP() << "No IQ captures available in " << kCapturesDir
                         << " (git-lfs pointer files are ignored; run `git lfs pull`)";
        }
        sample_rate_ = get_sample_rate(capture_file_);
        needs_resampling_ = std::abs(sample_rate_ - sync::kBootstrapSampleRateHz) > 1000.0;

        std::string meta = read_meta(capture_file_);
        size_t ann = meta.find("\"annotations\"");
        ASSERT_NE(ann, std::string::npos) << "no annotations in the .sigmf-meta";

        // bootstrap_fields is optional (synthetic captures have it, real captures may not)
        std::vector<long> fields = meta_integers(meta.substr(ann), "atsc3:bootstrap_fields", 3);
        has_expected_fields_ = (fields.size() == 3u);
        if (has_expected_fields_) {
            for (size_t i = 0; i < 3; i++) {
                fields_[i] = static_cast<uint8_t>(fields[i]);
            }
        }

        const std::string key = "\"core:sample_start\"";
        for (size_t at = meta.find(key, ann); at != std::string::npos;
             at = meta.find(key, at + key.size())) {
            bootstraps_.push_back(
                static_cast<size_t>(meta_integers(meta.substr(at), "core:sample_start", 1).at(0)));
        }
        ASSERT_FALSE(bootstraps_.empty()) << "no bootstrap annotation in the .sigmf-meta";
        first_bootstrap_ = bootstraps_[0];

        std::cout << "Using capture: " << capture_file_ << std::endl;
        std::cout << "Sample rate: " << sample_rate_ / 1e6 << " MS/s";
        if (needs_resampling_) {
            std::cout << " (will resample to " << sync::kBootstrapSampleRateHz / 1e6 << " MS/s)";
        }
        std::cout << std::endl;
    }

    // The capture at the bootstrap rate with narrowband lines (spurs, DC
    // offset) removed, aligned with the input: LineExcisor's delay is
    // flushed with zeros and dropped.
    std::vector<sample_t> bootstrap_stream(const sample_t* in, size_t n) {
        std::vector<sample_t> x = resample_to_bootstrap_rate(in, n);
        const size_t len = x.size();
        x.resize(len + sync::LineExcisor::kDelay);
        sync::LineExcisor excisor;
        std::vector<sample_t> out(x.size());
        excisor.process(x.data(), out.data(), x.size());
        if (excisor.get_capped_frames() > 0) {
            std::cout << "Line excision hit its bin limit in " << excisor.get_capped_frames()
                      << " frames" << std::endl;
        }
        return std::vector<sample_t>(out.begin() + sync::LineExcisor::kDelay, out.end());
    }

    // Resample data from capture rate to bootstrap rate if needed
    std::vector<sample_t> resample_to_bootstrap_rate(const sample_t* in, size_t n) {
        if (!needs_resampling_) {
            return std::vector<sample_t>(in, in + n);
        }

        dsp::ResamplerConfig cfg;
        cfg.input_rate_hz = static_cast<uint64_t>(sample_rate_);
        cfg.output_rate_hz = static_cast<uint64_t>(sync::kBootstrapSampleRateHz);
        dsp::Resampler resampler(cfg);

        // Output will be roughly n * (output_rate / input_rate) samples
        size_t max_out = static_cast<size_t>(
            static_cast<double>(n) * sync::kBootstrapSampleRateHz / sample_rate_ + 1000);
        std::vector<sample_t> out(max_out);
        size_t written = resampler.process(in, n, out.data(), max_out);
        out.resize(written);
        return out;
    }

    // Convert sample index from capture rate to bootstrap rate
    size_t to_bootstrap_rate_index(size_t capture_idx) const {
        if (!needs_resampling_)
            return capture_idx;
        return static_cast<size_t>(static_cast<double>(capture_idx) * sync::kBootstrapSampleRateHz /
                                   sample_rate_);
    }

    struct FrameSamples {
        std::vector<sample_t> samples;  // post-bootstrap rate, from the Preamble
        unsigned preamble_structure = 0;
    };

    // One Frame through the library front end: LineExcisor +
    // BootstrapDetector/BootstrapDecoder on the first 30 ms after the
    // annotated bootstrap for timing, CFO and the bootstrap signaling; the
    // Preamble starts right after the 4 bootstrap symbols (A/322 Figure
    // 4.2); CFO removed at the capture rate and resampled to the
    // bsr_coefficient rate from that exact (fractional) position. seconds:
    // how much of the capture after the bootstrap to take. The annotation
    // only locates the window. False with a test failure if the bootstrap
    // is not found; *eof if the window runs past the capture.
    bool frame_samples(std::ifstream& file, size_t ann, double seconds, FrameSamples* out,
                       bool* eof) {
        constexpr size_t kPre = 8192;
        *eof = false;
        if (ann < kPre) {
            *eof = true;
            return false;
        }
        const size_t window = kPre + static_cast<size_t>(seconds * sample_rate_);
        const size_t detect = std::min(window, kPre + static_cast<size_t>(0.03 * sample_rate_));
        std::vector<std::complex<float>> f32(window);
        file.clear();
        file.seekg(static_cast<std::streamoff>((ann - kPre) * sizeof(std::complex<float>)));
        file.read(reinterpret_cast<char*>(f32.data()),
                  static_cast<std::streamsize>(window * sizeof(std::complex<float>)));
        if (static_cast<size_t>(file.gcount()) < window * sizeof(std::complex<float>)) {
            *eof = true;
            return false;
        }
        std::vector<sample_t> raw(window);
        for (size_t i = 0; i < window; i++) {
            raw[i] = from_complex_float(f32[i]);
        }
        std::vector<sample_t> buf = bootstrap_stream(raw.data(), detect);
        sync::BootstrapDetector detector;
        sync::BootstrapDetection det = detector.process(buf.data(), buf.size());
        if (!det.detected || det.sample_index + sync::BootstrapDecoder::kInputLength > buf.size()) {
            ADD_FAILURE() << "bootstrap not detected";
            return false;
        }
        sync::FreqCorrectionConfig fc;
        fc.sample_rate_hz = sync::kBootstrapSampleRateHz;
        fc.initial_cfo_hz = det.cfo_hz;
        sync::FreqCorrection corrector(fc);
        std::vector<sample_t> corrected(buf.size());
        corrector.process(buf.data(), corrected.data(), buf.size());
        sync::BootstrapDecoder decoder;
        sync::BootstrapDecodeResult r;
        if (!decoder.decode(corrected.data() + det.sample_index, &r) || r.integer_cfo_bins != 0) {
            ADD_FAILURE() << "bootstrap not decoded";
            return false;
        }
        fc.sample_rate_hz = sample_rate_;
        sync::FreqCorrection raw_corrector(fc);
        std::vector<sample_t> raw_corrected(window);
        raw_corrector.process(raw.data(), raw_corrected.data(), window);
        const auto fs_int = static_cast<uint64_t>(std::llround(sample_rate_));
        const auto bs =
            static_cast<uint64_t>(static_cast<int64_t>(det.sample_index) + r.timing_offset);
        const uint64_t num = (bs + 4 * sync::kBootstrapSymbolLength) * fs_int;
        const uint64_t den = static_cast<uint64_t>(sync::kBootstrapSampleRateHz);
        dsp::ResamplerConfig rc;
        rc.input_rate_hz = fs_int;
        rc.output_rate_hz = static_cast<uint64_t>(
            std::llround(sync::bootstrap_post_sample_rate_hz(r.signaling.bsr_coefficient)));
        dsp::Resampler resampler(rc);
        if (!resampler.set_position({num / den, num % den, den})) {
            ADD_FAILURE() << "resampler position";
            return false;
        }
        out->samples.resize(window);
        out->samples.resize(resampler.process(raw_corrected.data(), window, out->samples.data(),
                                              out->samples.size()));
        out->preamble_structure = r.signaling.preamble_structure;
        return true;
    }

    std::string capture_file_;
    double sample_rate_ = 6.25e6;
    bool needs_resampling_ = false;
    bool has_expected_fields_ = false;
    std::vector<size_t> bootstraps_;  // annotated bootstrap starts (at capture rate)
    size_t first_bootstrap_ = 0;
    uint8_t fields_[3] = {};
};

// Test: Bootstrap detection with timing
TEST_P(IqReplayTest, BootstrapDetectionTiming) {
    auto source = hal::create_file_source(capture_file_, sample_rate_, false);
    ASSERT_NE(source, nullptr);

    // Read enough samples to cover the first bootstrap plus margin
    size_t samples_to_read = static_cast<size_t>((first_bootstrap_ + 500000) * sample_rate_ /
                                                 sync::kBootstrapSampleRateHz);
    if (!needs_resampling_) {
        samples_to_read = first_bootstrap_ + 500000;
    }
    samples_to_read = std::min(samples_to_read, size_t(4000000));

    std::vector<sample_t> raw_buf(samples_to_read);
    size_t raw_read = read_samples(*source, raw_buf.data(), raw_buf.size());
    raw_buf.resize(raw_read);

    // Resample to bootstrap rate if needed and remove narrowband lines
    std::vector<sample_t> buf = bootstrap_stream(raw_buf.data(), raw_buf.size());

    sync::BootstrapDetector detector;
    auto start = std::chrono::high_resolution_clock::now();

    constexpr size_t kChunkSize = 10000;
    bool detected = false;
    sync::BootstrapDetection detection;
    size_t total_samples = 0;

    while (total_samples < buf.size() && !detected) {
        size_t n = std::min(kChunkSize, buf.size() - total_samples);
        auto det = detector.process(buf.data() + total_samples, n);
        if (det.detected) {
            detected = true;
            detection = det;  // sample_index counts from the detector's reset
        }
        total_samples += n;
    }

    auto end = std::chrono::high_resolution_clock::now();
    auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(end - start).count();

    std::cout << "Bootstrap detection completed in " << ms << " ms" << std::endl;
    std::cout << "Processed " << total_samples << " samples ("
              << total_samples / sync::kBootstrapSampleRateHz * 1000 << " ms of signal)"
              << std::endl;

    ASSERT_TRUE(detected) << "No bootstrap detected";

    std::cout << "Bootstrap detected:" << std::endl;
    std::cout << "  Sample index: " << detection.sample_index << " (at bootstrap rate)"
              << std::endl;
    std::cout << "  CFO estimate: " << detection.cfo_hz << " Hz" << std::endl;
    std::cout << "  Metric: " << detection.metric << std::endl;

    // Compare detection position against annotation (converted to bootstrap rate)
    size_t expected_idx = to_bootstrap_rate_index(first_bootstrap_);
    EXPECT_NEAR(static_cast<double>(detection.sample_index), static_cast<double>(expected_idx),
                50.0)
        << "Bootstrap position mismatch";

    // The metric is what A/321's repetitions give at the reported start,
    // and removing lines did not lower it.
    std::vector<sample_t> unexcised = resample_to_bootstrap_rate(raw_buf.data(), raw_buf.size());
    ASSERT_LE(detection.sample_index + sync::kBootstrapSymbolLength, unexcised.size());
    const double expected = repetition_metric(buf, detection.sample_index);
    const double before_excision = repetition_metric(unexcised, detection.sample_index);
    std::cout << "  Repetition metric: " << expected << " (" << before_excision
              << " before line removal)" << std::endl;
    EXPECT_NEAR(detection.metric, expected, 0.005);
    EXPECT_GE(expected, before_excision - 0.01) << "line removal cost bootstrap correlation";
}

// Test: Frequency correction reduces residual CFO
TEST_P(IqReplayTest, FrequencyCorrectionReducesCfo) {
    auto source = hal::create_file_source(capture_file_, sample_rate_, false);
    ASSERT_NE(source, nullptr);

    // Read enough samples to cover the first bootstrap
    size_t samples_to_read = static_cast<size_t>((first_bootstrap_ + 100000) * sample_rate_ /
                                                 sync::kBootstrapSampleRateHz);
    if (!needs_resampling_) {
        samples_to_read = first_bootstrap_ + 100000;
    }

    std::vector<sample_t> raw_buf(samples_to_read);
    size_t raw_read = read_samples(*source, raw_buf.data(), raw_buf.size());
    raw_buf.resize(raw_read);

    // Resample to bootstrap rate and remove narrowband lines
    std::vector<sample_t> buf = bootstrap_stream(raw_buf.data(), raw_buf.size());

    // First detect bootstrap
    sync::BootstrapDetector detector;
    auto det = detector.process(buf.data(), buf.size());
    ASSERT_TRUE(det.detected) << "Bootstrap not detected";

    std::cout << "Original CFO: " << det.cfo_hz << " Hz" << std::endl;

    // Create frequency corrector (at bootstrap rate since data is resampled)
    sync::FreqCorrectionConfig fc_config;
    fc_config.sample_rate_hz = sync::kBootstrapSampleRateHz;
    fc_config.initial_cfo_hz = det.cfo_hz;
    sync::FreqCorrection corrector(fc_config);

    // Apply correction to samples
    std::vector<sample_t> corrected(buf.size());
    corrector.process(buf.data(), corrected.data(), buf.size());

    // Verify correction by running detection again on corrected signal
    sync::BootstrapDetector detector2;
    auto det2 = detector2.process(corrected.data(), corrected.size());

    std::cout << "Residual CFO after correction: " << det2.cfo_hz << " Hz" << std::endl;

    EXPECT_TRUE(det2.detected) << "Bootstrap not detected after correction";
    EXPECT_LT(std::abs(det2.cfo_hz), 50.0) << "Residual CFO after correction too large";
}

// Test: FFT engine produces valid output
TEST_P(IqReplayTest, FftEngineProducesValidOutput) {
    auto source = hal::create_file_source(capture_file_, sample_rate_, false);
    ASSERT_NE(source, nullptr);

    // Read some samples
    std::vector<sample_t> buf(kDataFftSize * 2);
    size_t n = read_samples(*source, buf.data(), buf.size());
    ASSERT_GE(n, kDataFftSize) << "Not enough samples read";

    // Create FFT engine
    ofdm::FftConfig fft_config;
    fft_config.size = ofdm::FftSize::k8K;
    fft_config.direction = ofdm::FftDirection::kForward;
    auto fft = ofdm::FftEngine::create(fft_config);
    ASSERT_NE(fft, nullptr);

    // Run FFT on first symbol-worth of data
    std::vector<sample_t> freq_data(kDataFftSize);
    fft->process(buf.data(), freq_data.data());

    // Verify we got frequency domain data
    double total_power = 0.0;
    double max_power = 0.0;
    size_t max_bin = 0;

    for (size_t i = 0; i < kDataFftSize; ++i) {
        double p = std::norm(to_complex_float(freq_data[i]));
        total_power += p;
        if (p > max_power) {
            max_power = p;
            max_bin = i;
        }
    }

    double avg_power = total_power / kDataFftSize;
    double avg_power_db = 10.0 * std::log10(avg_power + 1e-20);
    double peak_power_db = 10.0 * std::log10(max_power + 1e-20);

    std::cout << "FFT output:" << std::endl;
    std::cout << "  Average power: " << avg_power_db << " dB" << std::endl;
    std::cout << "  Peak power: " << peak_power_db << " dB (bin " << max_bin << ")" << std::endl;

    EXPECT_GT(avg_power, 1e-10) << "FFT output appears to be all zeros";
    // Not a spectral-shape check: these are the first 8192 samples at the
    // capture rate, not an OFDM symbol, and a synthetic capture has no
    // pilots at all. What a broken transform (garbage or a constant
    // array) fails and any real content passes is "not perfectly flat".
    EXPECT_GT(max_power, avg_power) << "Spectrum is perfectly flat -- FFT output looks degenerate";
}

// Test: detection, fractional CFO correction and bootstrap decoding
TEST_P(IqReplayTest, BootstrapDetectDecodeChain) {
    auto source = hal::create_file_source(capture_file_, sample_rate_, false);
    ASSERT_NE(source, nullptr);

    // Read enough samples to cover the first bootstrap plus decoding window
    size_t samples_to_read =
        static_cast<size_t>((first_bootstrap_ + sync::BootstrapDecoder::kInputLength + 50000) *
                            sample_rate_ / sync::kBootstrapSampleRateHz);
    if (!needs_resampling_) {
        samples_to_read = first_bootstrap_ + sync::BootstrapDecoder::kInputLength + 50000;
    }

    std::vector<sample_t> raw_buf(samples_to_read);
    size_t raw_read = read_samples(*source, raw_buf.data(), raw_buf.size());
    raw_buf.resize(raw_read);

    // Resample to bootstrap rate and remove narrowband lines
    std::vector<sample_t> buf = bootstrap_stream(raw_buf.data(), raw_buf.size());

    sync::BootstrapDetector detector;
    sync::BootstrapDetection det = detector.process(buf.data(), buf.size());
    ASSERT_TRUE(det.detected) << "Bootstrap not detected";
    ASSERT_LE(det.sample_index + sync::BootstrapDecoder::kInputLength, buf.size());

    sync::FreqCorrectionConfig fc_config;
    fc_config.sample_rate_hz = sync::kBootstrapSampleRateHz;
    fc_config.initial_cfo_hz = det.cfo_hz;
    sync::FreqCorrection corrector(fc_config);
    std::vector<sample_t> corrected(buf.size());
    corrector.process(buf.data(), corrected.data(), buf.size());

    sync::BootstrapDecoder decoder;
    sync::BootstrapDecodeResult r;
    ASSERT_TRUE(decoder.decode(corrected.data() + det.sample_index, &r))
        << "correlated=" << r.correlated << " termination_ok=" << r.termination_ok
        << " fields_ok=" << r.fields_ok;

    // Check timing against annotation (at bootstrap rate)
    size_t expected_idx = to_bootstrap_rate_index(first_bootstrap_);
    EXPECT_NEAR(static_cast<double>(det.sample_index + static_cast<size_t>(r.timing_offset)),
                static_cast<double>(expected_idx), 20.0);
    EXPECT_EQ(r.integer_cfo_bins, 0);

    // Compare decoded fields against expected values if available (synthetic captures)
    if (has_expected_fields_) {
        for (size_t i = 0; i < 3; i++) {
            EXPECT_EQ(r.fields[i], fields_[i]) << "bootstrap symbol " << i + 1;
        }
    }

    std::cout << "Bootstrap at sample " << det.sample_index << ": bsr_coefficient "
              << int(r.signaling.bsr_coefficient) << ", preamble_structure "
              << int(r.signaling.preamble_structure) << std::endl;
}

// Test: every annotated bootstrap (capture_iq.py's A/321 matched filter,
// independent of BootstrapDetector) whose decode window lies in the
// capture is detected, decoded and accepted by FrameSync at its annotated
// position, and FrameSync locks once it has seen two.
TEST_P(IqReplayTest, FrameSyncTracksBootstraps) {
    auto source = hal::create_file_source(capture_file_, sample_rate_, false);
    ASSERT_NE(source, nullptr);

    // Read all samples from capture
    std::vector<sample_t> raw_samples;
    std::vector<sample_t> chunk(65536);
    for (size_t n; (n = read_samples(*source, chunk.data(), chunk.size())) > 0;) {
        raw_samples.insert(raw_samples.end(), chunk.begin(), chunk.begin() + n);
    }

    // Resample to bootstrap rate and remove narrowband lines
    std::vector<sample_t> samples = bootstrap_stream(raw_samples.data(), raw_samples.size());

    sync::BootstrapDetector detector;
    sync::BootstrapDecoder decoder;
    sync::FrameSync frame_sync;
    std::vector<sync::FrameEvent> events;
    frame_sync.set_frame_callback([&](const sync::FrameEvent& e) { events.push_back(e); });
    std::vector<sample_t> window(sync::BootstrapDecoder::kInputLength);

    // A detection is reported a few samples after the last sample of
    // symbol 0; two symbols of margin covers it.
    constexpr size_t kLatency = 2 * sync::kBootstrapSymbolLength;
    constexpr size_t kChunk = 10000;  // < the detector holdoff: one detection at most
    size_t detections = 0;

    for (size_t pos = 0; pos < samples.size(); pos += kChunk) {
        size_t n = std::min(kChunk, samples.size() - pos);
        sync::BootstrapDetection det = detector.process(samples.data() + pos, n);
        if (det.detected) {
            size_t abs_idx = det.sample_index;  // counts from the detector's reset
            if (abs_idx + window.size() <= samples.size()) {
                sync::FreqCorrectionConfig fc_config;
                fc_config.sample_rate_hz = sync::kBootstrapSampleRateHz;
                fc_config.initial_cfo_hz = det.cfo_hz;
                sync::FreqCorrection corrector(fc_config);
                corrector.process(samples.data() + abs_idx, window.data(), window.size());
                sync::BootstrapDecodeResult r;
                if (decoder.decode(window.data(), &r)) {
                    size_t start = abs_idx + static_cast<size_t>(r.timing_offset);
                    EXPECT_TRUE(frame_sync.on_bootstrap(start, r.signaling)) << start;
                    detections++;
                }
            }
        }
        size_t searched = pos + n;
        frame_sync.mark_searched(searched > kLatency ? searched - kLatency : 0);
    }

    std::cout << "Detected " << detections << " bootstraps, " << events.size() << " frame events"
              << std::endl;

    std::vector<size_t> expected;
    for (size_t b : bootstraps_) {
        size_t at = to_bootstrap_rate_index(b);
        if (at + window.size() <= samples.size()) {
            expected.push_back(at);
        }
    }
    ASSERT_FALSE(expected.empty()) << "no annotated bootstrap fits in the capture";
    ASSERT_EQ(events.size(), expected.size());
    for (size_t i = 0; i < events.size(); i++) {
        // The annotation index is truncated on conversion to 6.144 MS/s.
        EXPECT_NEAR(static_cast<double>(events[i].sample_index), static_cast<double>(expected[i]),
                    2.0)
            << "frame " << i;
        EXPECT_EQ(events[i].frame_number, i);
        EXPECT_FALSE(events[i].predicted);
    }
    EXPECT_EQ(frame_sync.get_rejected_count(), 0u);
    EXPECT_EQ(frame_sync.get_state(),
              expected.size() > 1 ? sync::FrameSyncState::LOCKED : sync::FrameSyncState::ACQUIRING);
}

// Test: L1 signaling of every annotated Frame through the library chain
// (frame_samples()). Each Frame must pass both CRC-32s (A/322 6.1.2.2), an
// oracle independent of the receiver.
TEST_P(IqReplayTest, L1SignalingDecodesEveryFrame) {
    if (!needs_resampling_) {
        GTEST_SKIP() << "capture at the bootstrap rate (synthetic, no Preamble)";
    }
    std::ifstream file(capture_file_, std::ios::binary);
    ASSERT_TRUE(file.is_open());
    framing::L1Decoder l1;
    size_t basic_ok = 0, detail_ok = 0, frames = 0;
    for (size_t ann : bootstraps_) {
        FrameSamples f;
        bool eof = false;
        ASSERT_TRUE(frame_samples(file, ann, 0.03, &f, &eof) || eof) << "frame at " << ann;
        if (eof) {
            continue;
        }
        frames++;
        framing::L1DecodeResult res;
        l1.decode(f.samples.data(), f.samples.size(), f.preamble_structure, &res);
        basic_ok += res.basic_ok;
        detail_ok += res.detail_ok;
        EXPECT_TRUE(res.basic_ok) << "frame at " << ann << " (L1-Basic)";
        EXPECT_TRUE(res.detail_ok) << "frame at " << ann << " (L1-Detail: blocks "
                                   << res.detail_blocks_ok << "/" << res.detail_blocks
                                   << (res.unsupported ? ", unsupported feature" : "") << ")";
        if (frames == 1 && res.detail_ok) {
            const framing::L1Basic& b = res.basic;
            std::cout << "L1-Basic: preamble symbols " << res.preamble_symbols
                      << ", L1-Detail mode " << int(b.l1_detail_fec_type) + 1 << " ("
                      << b.l1_detail_size_bytes << " bytes), subframes "
                      << int(b.num_subframes) + 1 << "; L1-Detail version "
                      << int(res.detail.version) << ", BSID " << res.detail.bsid << std::endl;
            for (size_t sf = 0; sf < res.detail.subframes.size(); sf++) {
                for (const auto& plp : res.detail.subframes[sf].plps) {
                    std::cout << "  subframe " << sf << " PLP " << int(plp.id) << ": layer "
                              << int(plp.layer) << " fec_type " << int(plp.fec_type) << " mod "
                              << int(plp.mod) << " cod " << int(plp.cod) << " TI mode "
                              << int(plp.ti_mode) << ", " << plp.size << " cells" << std::endl;
                }
            }
        }
    }
    std::cout << "L1 decoded on " << frames << " frames: L1-Basic " << basic_ok << ", L1-Detail "
              << detail_ok << std::endl;
    EXPECT_GT(frames, 0u);
}

// Test: every PLP of consecutive Frames through framing::FrameReceiver
// (Subframe demodulation, time de-interleaving across Frames, LDPC, BCH).
// The oracle is the BCH code (A/322 6.1.2.1) plus a Baseband Packet header
// that parses (5.2.2). PLPs that are QPSK with a code rate of 4/15 or
// lower must decode every FEC Block: they carry at most 0.53 bit
// per cell, whose Shannon limit is -3.5 dB, ~10 dB under the ~7 dB
// per-carrier SNR of the 2026-12-13 captures. Only those are decoded (the
// others fail LDPC at full iterations on these captures, minutes of CPU).
// The first kFrames Frames are used: a 512-row CTI carrying 32400 cells
// per Frame needs 8 to fill.
TEST_P(IqReplayTest, PlpsDecodeFromConsecutiveFrames) {
    if (!needs_resampling_) {
        GTEST_SKIP() << "capture at the bootstrap rate (synthetic, no Preamble)";
    }
    constexpr size_t kFrames = 14;
    std::ifstream file(capture_file_, std::ios::binary);
    ASSERT_TRUE(file.is_open());
    struct Count {
        size_t blocks = 0, ldpc = 0, bch = 0, header = 0;
    };
    std::map<uint8_t, Count> counts;
    framing::FrameReceiver rx([&](uint8_t id, const uint8_t* bbp, size_t len,
                                  const framing::FecBlockResult& r) {
        Count& c = counts[id];
        c.blocks++;
        c.ldpc += r.ldpc_ok;
        c.bch += r.bch_ok;
        framing::BbpHeader h;
        c.header += r.bch_ok && framing::parse_bbp_header(bbp, len, &h);
    });
    std::map<uint8_t, framing::L1DetailPlp> plps;
    std::map<uint8_t, bool> robust;
    std::map<uint8_t, const char*> unsupported;
    size_t frames = 0;
    for (size_t i = 0; i + 1 < bootstraps_.size() && frames < kFrames; i++) {
        // Up to the next bootstrap, plus 3 ms for the resampler's tail.
        const double seconds =
            static_cast<double>(bootstraps_[i + 1] - bootstraps_[i]) / sample_rate_ + 0.003;
        FrameSamples f;
        bool eof = false;
        ASSERT_TRUE(frame_samples(file, bootstraps_[i], seconds, &f, &eof) || eof)
            << "frame at " << bootstraps_[i];
        if (eof) {
            break;
        }
        if (frames == 0) {
            framing::L1Decoder l1;
            framing::L1DecodeResult res;
            ASSERT_TRUE(l1.decode(f.samples.data(), f.samples.size(), f.preamble_structure, &res));
            for (size_t s = 0; s < res.detail.subframes.size(); s++) {
                for (size_t p = 0; p < res.detail.subframes[s].plps.size(); p++) {
                    const framing::L1DetailPlp& plp = res.detail.subframes[s].plps[p];
                    plps[plp.id] = plp;
                    framing::PlpDecoderConfig pc;
                    const char* why = nullptr;
                    if (!framing::plp_decoder_config(res.detail, s, p, &pc, &why)) {
                        unsupported[plp.id] = why;
                    }
                    robust[plp.id] = plp.mod == 0 && plp.cod <= 2;
                    if (robust[plp.id]) {
                        rx.select_plp(plp.id);
                    }
                }
            }
        }
        framing::FrameResult fr;
        ASSERT_TRUE(rx.process(f.samples.data(), f.samples.size(), f.preamble_structure, &fr))
            << "frame at " << bootstraps_[i] << ": " << (fr.error ? fr.error : "");
        frames++;
    }
    size_t robust_blocks = 0;
    for (const auto& [id, plp] : plps) {
        const Count& c = counts[id];
        const framing::PlpDecoder* d = rx.plp_decoder(id);
        std::cout << "PLP " << int(id) << " (layer " << int(plp.layer) << ", mod " << int(plp.mod)
                  << ", cod " << int(plp.cod) << ", fec_type " << int(plp.fec_type) << ", TI mode "
                  << int(plp.ti_mode) << "): ";
        if (!robust[id]) {
            std::cout << "not selected (needs more SNR than the test assumes)" << std::endl;
            continue;
        }
        if (d == nullptr) {
            std::cout << "not decoded: "
                      << (unsupported.count(id) ? unsupported[id] : "no FEC Block") << std::endl;
            EXPECT_FALSE(robust[id]) << "PLP " << int(id) << " is robust but not decoded";
            continue;
        }
        std::cout << c.blocks << " FEC Blocks over " << frames << " Frames, LDPC " << c.ldpc
                  << ", BCH " << c.bch << ", BBP header " << c.header << ", resyncs "
                  << d->resyncs() << std::endl;
        if (robust[id]) {
            robust_blocks += c.blocks;
            EXPECT_GT(c.blocks, 0u) << "PLP " << int(id);
            EXPECT_EQ(c.bch, c.blocks) << "PLP " << int(id);
            EXPECT_EQ(c.header, c.blocks) << "PLP " << int(id);
            EXPECT_EQ(d->resyncs(), 0u) << "PLP " << int(id);
        }
    }
    std::cout << "robust PLP FEC Blocks checked: " << robust_blocks << std::endl;
    EXPECT_GT(frames, 0u);
}

// Test: the raw capture streamed through framing::StreamReceiver in fixed
// chunks, with no timing from the annotations: each Frame's bootstrap must
// land on an annotation (capture_iq.py's separate matched filter), every
// complete Frame must decode, and the robust PLPs (QPSK, code rate 4/15 or
// lower, see PlpsDecodeFromConsecutiveFrames) must pass BCH with a parsing
// BBP header on every FEC Block. The input stops 10 ms after the bootstrap
// of Frame kFrames, so that Frame is cut short and is not counted.
TEST_P(IqReplayTest, StreamReceiverDecodesTheRawStream) {
    if (!needs_resampling_) {
        GTEST_SKIP() << "capture at the bootstrap rate (synthetic, no Preamble)";
    }
    constexpr size_t kFrames = 14;
    ASSERT_GT(bootstraps_.size(), kFrames);
    std::ifstream file(capture_file_, std::ios::binary);
    ASSERT_TRUE(file.is_open());

    std::vector<uint8_t> robust;
    {
        FrameSamples f;
        bool eof = false;
        ASSERT_TRUE(frame_samples(file, bootstraps_[0], 0.03, &f, &eof));
        framing::L1Decoder l1;
        framing::L1DecodeResult res;
        ASSERT_TRUE(l1.decode(f.samples.data(), f.samples.size(), f.preamble_structure, &res));
        for (const auto& sf : res.detail.subframes) {
            for (const auto& plp : sf.plps) {
                if (plp.mod == 0 && plp.cod <= 2) {
                    robust.push_back(plp.id);
                }
            }
        }
    }
    ASSERT_FALSE(robust.empty());

    std::map<uint8_t, size_t> blocks, good;
    framing::StreamReceiverConfig cfg;
    cfg.input_rate_hz = static_cast<uint64_t>(std::llround(sample_rate_));
    std::vector<uint64_t> starts;
    size_t frames_ok = 0;
    framing::StreamReceiver rx(
        cfg,
        [&](uint8_t id, const uint8_t* bbp, size_t len, const framing::FecBlockResult& r) {
            framing::BbpHeader h;
            blocks[id]++;
            good[id] += r.bch_ok && framing::parse_bbp_header(bbp, len, &h);
        },
        [&](const framing::FrameEvent& e) {
            starts.push_back(e.bootstrap_sample);
            frames_ok += e.result->ok && starts.size() <= kFrames;
            if (starts.size() <= kFrames) {
                EXPECT_TRUE(e.result->ok) << "Frame at " << e.bootstrap_sample << ": "
                                          << (e.result->error ? e.result->error : "");
                EXPECT_FALSE(e.truncated);
            }
        });
    for (uint8_t id : robust) {
        rx.select_plp(id);
    }
    const size_t end = bootstraps_[kFrames] + static_cast<size_t>(0.01 * sample_rate_);
    std::vector<std::complex<float>> f32(1 << 16);
    std::vector<sample_t> chunk(f32.size());
    file.clear();
    file.seekg(0);
    for (size_t at = 0; at < end;) {
        const size_t n = std::min(f32.size(), end - at);
        file.read(reinterpret_cast<char*>(f32.data()),
                  static_cast<std::streamsize>(n * sizeof(std::complex<float>)));
        ASSERT_EQ(static_cast<size_t>(file.gcount()), n * sizeof(std::complex<float>));
        for (size_t i = 0; i < n; i++) {
            chunk[i] = from_complex_float(f32[i]);
        }
        rx.process(chunk.data(), n);
        at += n;
    }
    rx.flush();

    const framing::StreamStats& st = rx.stats();
    std::cout << "StreamReceiver: bootstraps detected " << st.bootstraps_detected << ", decoded "
              << st.bootstraps_decoded << ", rejected " << st.bootstraps_rejected << "; Frames "
              << st.frames << ", ok " << st.frames_ok << ", truncated " << st.frames_truncated
              << std::endl;
    ASSERT_EQ(starts.size(), kFrames + 1);
    for (size_t i = 0; i <= kFrames; i++) {
        EXPECT_NEAR(static_cast<double>(starts[i]), static_cast<double>(bootstraps_[i]), 8.0)
            << "Frame " << i;
    }
    EXPECT_EQ(frames_ok, kFrames);
    for (uint8_t id : robust) {
        std::cout << "PLP " << int(id) << ": " << blocks[id] << " FEC Blocks, " << good[id]
                  << " BCH-ok with a BBP header" << std::endl;
        EXPECT_GT(blocks[id], 0u) << "PLP " << int(id);
        EXPECT_EQ(good[id], blocks[id]) << "PLP " << int(id);
    }
}

// Test: a Frame longer than StreamReceiver's buffer (as after a missed
// bootstrap) is handed over when the buffer fills, marked truncated, and
// fails visibly instead of stalling the stream.
TEST_P(IqReplayTest, StreamReceiverReportsAFrameLongerThanItsBuffer) {
    if (!needs_resampling_) {
        GTEST_SKIP() << "capture at the bootstrap rate (synthetic, no Preamble)";
    }
    ASSERT_GE(bootstraps_.size(), 2u);
    const double frame_s = static_cast<double>(bootstraps_[1] - bootstraps_[0]) / sample_rate_;
    framing::StreamReceiverConfig cfg;
    cfg.input_rate_hz = static_cast<uint64_t>(std::llround(sample_rate_));
    cfg.max_frame_seconds = frame_s / 4;
    std::vector<bool> truncated, ok;
    std::vector<std::string> errors;
    framing::StreamReceiver rx(
        cfg, [](uint8_t, const uint8_t*, size_t, const framing::FecBlockResult&) {},
        [&](const framing::FrameEvent& e) {
            truncated.push_back(e.truncated);
            ok.push_back(e.result->ok);
            errors.push_back(e.result->error ? e.result->error : "");
        });
    std::ifstream file(capture_file_, std::ios::binary);
    ASSERT_TRUE(file.is_open());
    const size_t end = bootstraps_[0] + static_cast<size_t>(frame_s / 2 * sample_rate_);
    std::vector<std::complex<float>> f32(end);
    file.read(reinterpret_cast<char*>(f32.data()),
              static_cast<std::streamsize>(end * sizeof(std::complex<float>)));
    ASSERT_EQ(static_cast<size_t>(file.gcount()), end * sizeof(std::complex<float>));
    std::vector<sample_t> x(end);
    for (size_t i = 0; i < end; i++) {
        x[i] = from_complex_float(f32[i]);
    }
    rx.process(x.data(), x.size());
    ASSERT_EQ(truncated.size(), 1u);  // before flush(): the buffer filled
    EXPECT_TRUE(truncated[0]);
    EXPECT_FALSE(ok[0]);
    EXPECT_EQ(errors[0], "samples end before the Frame does");
    EXPECT_EQ(rx.stats().frames_truncated, 1u);
}

// Test: Signal quality metrics from capture
TEST_P(IqReplayTest, SignalQualityMetrics) {
    auto source = hal::create_file_source(capture_file_, sample_rate_, false);
    ASSERT_NE(source, nullptr);

    constexpr size_t kNumSamples = 100000;
    std::vector<sample_t> buf(kNumSamples);
    size_t n = read_samples(*source, buf.data(), buf.size());

    // Calculate power statistics
    double sum_power = 0.0;
    double max_power = 0.0;
    double sum_power_sq = 0.0;

    for (size_t i = 0; i < n; ++i) {
        // Same reason as BootstrapToFftChain above: dBFS is only
        // meaningful against the normalized [-1, 1) float domain, not
        // raw Q1.15 int16 values.
        double p = std::norm(to_complex_float(buf[i]));
        sum_power += p;
        sum_power_sq += p * p;
        max_power = std::max(max_power, p);
    }

    double avg_power = sum_power / n;
    double variance = (sum_power_sq / n) - (avg_power * avg_power);
    double std_dev = std::sqrt(variance);

    double avg_power_dbfs = 10.0 * std::log10(avg_power + 1e-20);
    double peak_power_dbfs = 10.0 * std::log10(max_power + 1e-20);
    double papr_db = peak_power_dbfs - avg_power_dbfs;
    double crest_factor = std::sqrt(max_power / avg_power);

    std::cout << "\n=== Signal Quality Metrics ===" << std::endl;
    std::cout << "Samples analyzed: " << n << std::endl;
    std::cout << "Average power: " << avg_power_dbfs << " dBFS" << std::endl;
    std::cout << "Peak power: " << peak_power_dbfs << " dBFS" << std::endl;
    std::cout << "PAPR: " << papr_db << " dB" << std::endl;
    std::cout << "Crest factor: " << crest_factor << std::endl;
    std::cout << "Power std dev: " << std_dev << std::endl;

    // Verify reasonable signal characteristics
    EXPECT_GT(avg_power_dbfs, -20.0) << "Signal too weak";
    EXPECT_LT(avg_power_dbfs, 0.0) << "Signal saturating";
    // Note: PAPR can be low over short measurement windows or with AGC compression
    // Typical OFDM PAPR is 7-12 dB over long windows, but varies with capture conditions
    EXPECT_GT(papr_db, 0.1) << "PAPR unreasonably low (signal may be DC)";
    EXPECT_LT(papr_db, 20.0) << "PAPR too high";
}

std::string capture_name(const ::testing::TestParamInfo<std::string>& info) {
    std::string name = std::filesystem::path(info.param).stem().string();
    for (char& c : name) {
        if (!std::isalnum(static_cast<unsigned char>(c))) {
            c = '_';
        }
    }
    return name.empty() ? "none" : name;
}

INSTANTIATE_TEST_SUITE_P(Captures, IqReplayTest, ::testing::ValuesIn(capture_files()),
                         capture_name);

}  // namespace
}  // namespace integration
}  // namespace atsc3
