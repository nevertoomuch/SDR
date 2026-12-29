#include "monitor.hpp"

#include <algorithm>
#include <cmath>

namespace sdr {

void Trace::discontinuity() {
    sum = {};
    history.fill({});
}

void Trace::update(const int16_t *data, size_t count, const modem::Frame *frame, size_t packet) {
    if (!count) return;
    std::lock_guard<std::mutex> lock(mutex);
    const bool e2e = !frame && !packet;
    if (e2e) samples.clear();
    double power = 0;
    view.peak = 0;
    for (size_t j = 0; j < count; ++j) {
        const size_t index = view.samples + j;
        const IQ x(data[2*j], data[2*j+1]);
        power += std::norm(x);
        view.peak = std::max(view.peak, std::max(std::abs(x.real()), std::abs(x.imag())));
        if (view.has_rx) {
            auto &old = history[index % SPS];
            sum += x - old;
            old = x;
            if (e2e && (index+1) % SPS == 0) symbols.push_back(sum / 32768.0);
        } else if (index % SPS == 0) {
            const size_t pos = packet ? index % (2 * packet) : 0;
            if (!packet || (pos >= modem::BARKER_SIZE * SPS && pos < packet && x != IQ{}))
                symbols.push_back(x / 32768.0);
        }
        if (e2e || index % SPS == 0)
            samples.push_back({(e2e ? j : index) * 1000.0 / FS, x, sum / double(SPS)});
    }
    if (!e2e) {
        constexpr size_t capacity = size_t(0.120 * FS) / SPS;
        while (samples.size() > capacity) samples.pop_front();
    }
    if (frame) view.decoded = *frame;
    while (symbols.size() > std::max<size_t>(modem::TEXT_BITS, modem::N)) symbols.pop_front();
    view.rms = std::sqrt(power / count);
    view.samples += count;
    if (e2e) {
        for (size_t i = 0; i + FFT_SIZE <= count; i += FFT_SIZE) spectrum(data + 2*i);
    } else if (view.buffers % 8 == 0 && count >= FFT_SIZE) spectrum(data);
    ++view.buffers;
}

void Trace::spectrum(const int16_t *data) {
    std::vector<IQ> bins(FFT_SIZE);
    for (int i = 0; i < FFT_SIZE; ++i) {
        double hann = 0.5 - 0.5 * std::cos(2 * modem::CARRIER_PI * i / (FFT_SIZE - 1));
        bins[i] = IQ(data[2*i], data[2*i+1]) * (hann / 32768);
    }
    fft(bins);
    auto &rows = view.waterfall_db;
    if (view.waterfall_filled == WATERFALL_ROWS)
        rows.erase(rows.begin(), rows.begin() + FFT_SIZE);
    else ++view.waterfall_filled;
    for (int i = 0; i < FFT_SIZE; ++i) {
        double magnitude = std::abs(bins[(i + FFT_SIZE/2) % FFT_SIZE]) / FFT_SIZE;
        rows.push_back(20 * std::log10(magnitude + 1e-12));
    }
}

void Trace::constellation(const std::vector<IQ> &before, const std::vector<IQ> &after) {
    std::lock_guard<std::mutex> lock(mutex);
    raw_symbols = before;
    corrected_symbols = after;
}

PlotSnapshot Trace::snapshot(bool corrected) {
    std::lock_guard<std::mutex> lock(mutex);
    PlotSnapshot result = view;
    result.ms.reserve(samples.size());
    result.raw_i.reserve(samples.size());
    result.raw_q.reserve(samples.size());
    result.filt_i.reserve(samples.size());
    result.filt_q.reserve(samples.size());
    for (const auto &point : samples) {
        result.ms.push_back(point.ms);
        result.raw_i.push_back(point.raw.real());
        result.raw_q.push_back(point.raw.imag());
        result.filt_i.push_back(point.filtered.real());
        result.filt_q.push_back(point.filtered.imag());
    }
    auto split = [&](const auto &points) {
        for (auto z : points) {
            result.sym_i.push_back(z.real());
            result.sym_q.push_back(z.imag());
        }
    };
    result.corrected = !corrected_symbols.empty();
    if (result.corrected) split(corrected ? corrected_symbols : raw_symbols);
    else if (view.decoded.frames) split(view.decoded.synced_symbols);
    else split(symbols);
    return result;
}

}
