#pragma once

#include "modem.hpp"

#include <deque>
#include <mutex>

namespace sdr {

inline constexpr int FFT_SIZE = 256, WATERFALL_ROWS = 128;

struct PlotSnapshot {
    std::vector<double> ms, raw_i, raw_q, filt_i, filt_q, sym_i, sym_q;
    std::vector<float> waterfall_db;
    modem::Frame decoded;
    double peak = 0, rms = 0;
    size_t buffers = 0, samples = 0;
    int waterfall_filled = 0;
    bool has_rx = false, corrected = false;
};

class Trace {
public:
    explicit Trace(bool receive) { view.has_rx = receive; }
    void update(const int16_t *data, size_t count, const modem::Frame *frame = nullptr,
                size_t packet = 0);
    void constellation(const std::vector<IQ> &before, const std::vector<IQ> &after);
    void discontinuity();
    PlotSnapshot snapshot(bool corrected = true);

private:
    struct Sample { double ms; IQ raw, filtered; };
    std::mutex mutex;
    PlotSnapshot view;
    std::deque<Sample> samples;
    std::deque<IQ> symbols;
    std::vector<IQ> raw_symbols, corrected_symbols;
    std::array<IQ, SPS> history{};
    IQ sum{};
    void spectrum(const int16_t *data);
};

}
