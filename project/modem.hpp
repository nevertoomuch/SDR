#pragma once

#include "dsp.hpp"
#include "tx_bits.h"
#include <cstdint>
#include <cstdio>
#include <memory>
#include <string>

namespace sdr::modem {

inline constexpr int TEXT_MAX = 128;
inline constexpr int BARKER_SIZE = 13;

inline constexpr int N = static_cast<int>(TX_BITS.size());
static_assert(N > 0, "TX_BITS не должен быть пустым");
static_assert([] {
    for (auto bit : TX_BITS) if (bit != 0 && bit != 1) return false;
    return true;
}(), "TX_BITS содержит значение, отличное от 0 и 1");

inline constexpr int HEADER_BYTES = 5;
inline constexpr int FRAME_BYTES = HEADER_BYTES + TEXT_MAX + 2;
inline constexpr int TEXT_BITS = FRAME_BYTES * 8;
inline constexpr int bit_count(bool text) { return text ? TEXT_BITS : N; }
inline constexpr int symbol_count(bool qpsk, bool text) {
    return (bit_count(text) + (qpsk ? 1 : 0)) / (qpsk ? 2 : 1);
}
inline constexpr double BARKER_THRESHOLD = 0.80;
inline constexpr int frame_symbol_count(bool qpsk, bool text) { return BARKER_SIZE + symbol_count(qpsk, text); }
inline constexpr int packet_samples(bool qpsk, bool text) { return frame_symbol_count(qpsk, text) * SPS; }
inline constexpr double TIMING_KP = 0.12;
inline constexpr double TIMING_KI = 0.00012;
inline constexpr double CARRIER_PI = 3.14159265358979323846;
inline constexpr double COSTAS_KP = 0.12;
inline constexpr double COSTAS_KI = 0.002;


struct Mode {
    bool qpsk = false, pattern = false;
    size_t packet_samples() const;
};

struct Sync {
    bool gardner = true, coarse = true, costas = true;
};

struct Frame {
    std::string bits, message;
    uint16_t message_id = 0;
    size_t frames = 0, rejected = 0;
    size_t start_sample = 0;
    double on_off_ratio = 0, barker_offset = 0;
    double phase_rad = 0, costas_error = 0, barker_phase_deg = 0;
    int errors_to_local_pattern = 0;
    double barker_correlation = 0, coarse_cfo_hz = 0, residual_cfo_hz = 0;
    double timing_error = 0, strobe_phase = 0;
    std::vector<IQ> synced_symbols;
};

bool valid_text(const std::string &text);
std::string local_bits();

class Transmitter {
public:
    Transmitter(Mode mode, const std::string &text);
    void request(const std::string &text);
    void fill(int16_t *out, size_t count, double amplitude);
private:
    Mode mode;
    size_t pos = 0, length;
    uint16_t id = 0;
    std::string pending;
    bool changed = false;
    std::vector<IQ> wave;
    void update();
};

class Decoder {
public:
    explicit Decoder(Mode mode);
    ~Decoder();
    void feed(const int16_t *data, size_t n, Sync sync = {}, FILE *symbols = nullptr);
    const Frame &latest() const;
    void discontinuity();
private:
    struct Impl;
    std::unique_ptr<Impl> impl;
};

} // namespace sdr::modem
