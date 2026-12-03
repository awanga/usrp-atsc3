// SPDX-License-Identifier: MPL-2.0
// SPDX-FileCopyrightText: 2026 Alfred Wanga
//
// test_signal_chain.cc — Integration tests for ATSC 3.0 signal chain
//
// Tests the complete signal flow from IQ capture through bootstrap detection
// and L1 decoding to ConfigBus distribution. Supports captures at any
// sample rate (resamples to 6.144 MS/s for bootstrap processing).
//
// Requires ATSC 3.0 IQ captures in test/captures/ (via git-lfs)

#include "bootstrap_detector.h"
#include "config_bus.h"
#include "iq_source.h"
#include "iq_source_factory.h"
#include "line_excisor.h"
#include "resampler.h"

#include <cmath>
#include <filesystem>
#include <fstream>
#include <gtest/gtest.h>
#include <iostream>
#include <string>
#include <vector>

namespace atsc3 {
namespace integration {
namespace {

// Path to test captures directory (relative to source root, not build dir)
#ifndef SOURCE_DIR
#define SOURCE_DIR ".."
#endif
const std::string kCapturesDir = std::string(SOURCE_DIR) + "/test/captures";

// Bootstrap processing rate (A/321)
constexpr double kBootstrapSampleRate = 6.144e6;

// Parse sample rate from SigMF metadata
double get_sample_rate(const std::string& capture_file) {
    namespace fs = std::filesystem;
    std::string meta_file = fs::path(capture_file).replace_extension(".sigmf-meta").string();

    std::ifstream f(meta_file);
    if (!f.is_open()) {
        return kBootstrapSampleRate;  // Default
    }

    std::string content((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
    const std::string key = "\"core:sample_rate\"";
    size_t pos = content.find(key);
    if (pos != std::string::npos) {
        pos = content.find(":", pos + key.size());
        if (pos != std::string::npos) {
            pos++;
            while (pos < content.size() && (content[pos] == ' ' || content[pos] == '\t')) {
                pos++;
            }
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
    return kBootstrapSampleRate;
}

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

// Helper to find an available capture file
std::string find_capture_file() {
    namespace fs = std::filesystem;

    // Try to find any .sigmf-data file
    for (const auto& entry : fs::directory_iterator(kCapturesDir)) {
        if (entry.path().extension() == ".sigmf-data" && !is_lfs_pointer(entry.path().string())) {
            return entry.path().string();
        }
    }
    return "";
}

// Test observer that records configuration updates
class TestConfigObserver : public config::ConfigObserver {
public:
    void on_config_update(const config::Atsc3Config& config) override {
        last_config_ = config;
        update_count_++;
    }

    const config::Atsc3Config& get_last_config() const {
        return last_config_;
    }

    int get_update_count() const {
        return update_count_;
    }

private:
    config::Atsc3Config last_config_;
    int update_count_ = 0;
};

// Test fixture for signal chain tests
class SignalChainTest : public ::testing::Test {
protected:
    void SetUp() override {
        capture_file_ = find_capture_file();
        if (capture_file_.empty()) {
            GTEST_SKIP() << "No IQ captures available in " << kCapturesDir
                         << " (git-lfs pointer files are ignored; run `git lfs pull`)";
        }
        sample_rate_ = get_sample_rate(capture_file_);
        needs_resampling_ = std::abs(sample_rate_ - kBootstrapSampleRate) > 1000.0;
        std::cout << "Capture: " << capture_file_ << " at " << sample_rate_ / 1e6 << " MS/s";
        if (needs_resampling_) {
            std::cout << " (will resample to " << kBootstrapSampleRate / 1e6 << " MS/s)";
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
        cfg.output_rate_hz = static_cast<uint64_t>(kBootstrapSampleRate);
        dsp::Resampler resampler(cfg);

        size_t max_out = static_cast<size_t>(
            static_cast<double>(n) * kBootstrapSampleRate / sample_rate_ + 1000);
        std::vector<sample_t> out(max_out);
        size_t written = resampler.process(in, n, out.data(), max_out);
        out.resize(written);
        return out;
    }

    std::string capture_file_;
    double sample_rate_ = kBootstrapSampleRate;
    bool needs_resampling_ = false;
};

// Test: FileSource can load real IQ capture
TEST_F(SignalChainTest, FileSourceLoadsCapture) {
    auto source = hal::create_file_source(capture_file_, sample_rate_, false);
    ASSERT_NE(source, nullptr) << "Failed to create FileSource for " << capture_file_;

    EXPECT_TRUE(source->is_connected());
    EXPECT_EQ(source->get_sample_rate(), sample_rate_);

    // Read some samples
    std::vector<std::complex<float>> buf(10000);
    size_t n = source->read(buf.data(), buf.size());
    EXPECT_GT(n, 0) << "Failed to read samples from capture";

    // Verify samples are not all zeros
    double power = 0.0;
    for (size_t i = 0; i < n; ++i) {
        power += std::norm(buf[i]);
    }
    power /= n;
    double power_dbfs = 10.0 * std::log10(power + 1e-20);

    std::cout << "Read " << n << " samples, power = " << power_dbfs << " dBFS" << std::endl;

    EXPECT_GT(power, 1e-10) << "Samples appear to be all zeros";
}

// Test: Bootstrap detection on real capture
TEST_F(SignalChainTest, BootstrapDetectionOnCapture) {
    auto source = hal::create_file_source(capture_file_, sample_rate_, false);
    ASSERT_NE(source, nullptr);

    // Read enough samples for bootstrap detection (~500ms worth at capture rate)
    size_t samples_to_read = static_cast<size_t>(sample_rate_ * 0.5);
    std::vector<sample_t> raw_buf(samples_to_read);
    size_t raw_read = read_samples(*source, raw_buf.data(), raw_buf.size());
    raw_buf.resize(raw_read);

    // Resample to bootstrap rate if needed and remove narrowband lines
    std::vector<sample_t> buf = bootstrap_stream(raw_buf.data(), raw_buf.size());

    sync::BootstrapDetector detector;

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

    std::cout << "Processed " << total_samples << " samples (at bootstrap rate)" << std::endl;

    if (detected) {
        std::cout << "Bootstrap detected at sample " << detection.sample_index << std::endl;
        std::cout << "  CFO estimate: " << detection.cfo_hz << " Hz" << std::endl;
        std::cout << "  Detection metric: " << detection.metric << std::endl;
    }

    EXPECT_TRUE(detected) << "No bootstrap detected in capture (may not be ATSC 3.0 or corrupted)";
}

// Test: ConfigBus distributes configuration to observers
TEST_F(SignalChainTest, ConfigBusDistribution) {
    config::ConfigBus bus;

    // Register multiple observers
    TestConfigObserver observer1;
    TestConfigObserver observer2;
    TestConfigObserver observer3;

    EXPECT_TRUE(bus.register_observer(&observer1));
    EXPECT_TRUE(bus.register_observer(&observer2));
    EXPECT_TRUE(bus.register_observer(&observer3));

    EXPECT_EQ(bus.num_observers(), 3u);

    // Create a test configuration
    config::Atsc3Config test_config;
    test_config.valid = true;
    test_config.fft_size = config::FftSize::FFT_16K;
    test_config.guard_interval = config::GuardInterval::GI7_2048;
    test_config.pilot_pattern = config::PilotPattern::SP12_2;
    test_config.num_plps = 1;
    test_config.plps[0].plp_id = 0;
    test_config.plps[0].modulation = config::Modulation::QAM64;
    test_config.plps[0].code_rate = config::CodeRate::RATE_7_15;

    // Publish configuration
    bus.publish(test_config);

    // Verify all observers received the update
    EXPECT_EQ(observer1.get_update_count(), 1);
    EXPECT_EQ(observer2.get_update_count(), 1);
    EXPECT_EQ(observer3.get_update_count(), 1);

    // Verify configuration matches
    EXPECT_TRUE(observer1.get_last_config().valid);
    EXPECT_EQ(observer1.get_last_config().fft_size, config::FftSize::FFT_16K);
    EXPECT_EQ(observer1.get_last_config().pilot_pattern, config::PilotPattern::SP12_2);
    EXPECT_EQ(observer1.get_last_config().plps[0].modulation, config::Modulation::QAM64);

    EXPECT_EQ(bus.get_publish_count(), 1u);
}

// Test: Multiple configuration updates
TEST_F(SignalChainTest, MultipleConfigUpdates) {
    config::ConfigBus bus;
    TestConfigObserver observer;

    bus.register_observer(&observer);

    // Publish multiple configurations
    for (int i = 0; i < 5; ++i) {
        config::Atsc3Config cfg;
        cfg.valid = true;
        cfg.num_plps = i + 1;
        bus.publish(cfg);
    }

    EXPECT_EQ(observer.get_update_count(), 5);
    EXPECT_EQ(observer.get_last_config().num_plps, 5);
    EXPECT_EQ(bus.get_publish_count(), 5u);
}

// Test: Observer unregistration
TEST_F(SignalChainTest, ObserverUnregistration) {
    config::ConfigBus bus;

    TestConfigObserver observer1;
    TestConfigObserver observer2;

    bus.register_observer(&observer1);
    bus.register_observer(&observer2);

    EXPECT_EQ(bus.num_observers(), 2u);

    // Unregister one observer
    bus.unregister_observer(&observer1);
    EXPECT_EQ(bus.num_observers(), 1u);

    // Publish - only observer2 should receive
    config::Atsc3Config cfg;
    cfg.valid = true;
    bus.publish(cfg);

    EXPECT_EQ(observer1.get_update_count(), 0);
    EXPECT_EQ(observer2.get_update_count(), 1);
}

// Test: Signal power measurement from capture
TEST_F(SignalChainTest, SignalPowerMeasurement) {
    auto source = hal::create_file_source(capture_file_, sample_rate_, false);
    ASSERT_NE(source, nullptr);

    // Read a chunk of samples
    constexpr size_t kNumSamples = 100000;
    std::vector<std::complex<float>> buf(kNumSamples);
    size_t n = source->read(buf.data(), buf.size());
    ASSERT_GT(n, 1000u);

    // Calculate power statistics
    double sum_power = 0.0;
    double max_power = 0.0;
    for (size_t i = 0; i < n; ++i) {
        double p = std::norm(buf[i]);
        sum_power += p;
        max_power = std::max(max_power, p);
    }
    double avg_power = sum_power / n;
    double avg_power_dbfs = 10.0 * std::log10(avg_power + 1e-20);
    double peak_power_dbfs = 10.0 * std::log10(max_power + 1e-20);
    double papr_db = peak_power_dbfs - avg_power_dbfs;

    std::cout << "Signal power analysis:" << std::endl;
    std::cout << "  Average power: " << avg_power_dbfs << " dBFS" << std::endl;
    std::cout << "  Peak power: " << peak_power_dbfs << " dBFS" << std::endl;
    std::cout << "  PAPR: " << papr_db << " dB" << std::endl;

    // ATSC 3.0 OFDM signals have ~7-12 dB PAPR over long windows.
    // With short sample windows (100k samples) and compression, measured
    // PAPR can be lower. We check for basic signal presence.
    // Threshold of 0.4 dB allows for measurement variability while still
    // detecting severely clipped signals (PAPR near 0).
    EXPECT_GT(avg_power_dbfs, -40.0) << "Signal too weak";
    EXPECT_LT(avg_power_dbfs, 0.0) << "Signal saturating";
    EXPECT_GT(papr_db, 0.4) << "PAPR too low - signal appears clipped";
    EXPECT_LT(papr_db, 20.0) << "PAPR too high - may indicate noise only";
}

}  // namespace
}  // namespace integration
}  // namespace atsc3
