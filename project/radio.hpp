#pragma once

#include "modem.hpp"
#ifdef SDR_GUI
#include "monitor.hpp"
#endif
#include <atomic>
#include <mutex>
#include <optional>

namespace sdr {

struct Options {
    bool tx = false, qpsk = false, gui = false, pattern = false;
    bool e2e = false, demo = false, direct = false;
    double offset = 4250, noise = 0;
    int pilot_skip = 2;
    std::string input, output = "received.bin";
    double frequency = 800e6;
    std::string uri = "usb:", message = "PRIVET_SDR_2026";
};

inline std::atomic<bool> interrupted{false};

// Настройки одного запуска и обмен данными с окном.
struct Monitor {
    explicit Monitor(const Options &o)
        : gain(o.tx ? -10 : 40), frequency(o.frequency), offset(o.offset), noise(o.noise) {}
    std::atomic<bool> stop{false}, connected{false}, finished{false};
    std::atomic<double> gain, frequency, offset, noise, amplitude{2000};
    std::atomic<bool> gardner{true}, coarse{true}, costas{true};
    std::atomic<bool> pause{false}, record{false};
    std::atomic<size_t> current{0}, total{0}, repaired{0}, rejected{0}, pass{0};
    std::atomic<double> offset_hz{0};
    std::string result, error; // Читаются после завершения рабочего потока.
    std::mutex mutex;
    std::optional<std::string> requested;
    std::string notice;
    bool stopping() const { return stop || interrupted; }
    modem::Sync sync_settings() const { return {gardner.load(), coarse.load(), costas.load()}; }
    void request_text(const std::string &text) {
        std::lock_guard<std::mutex> lock(mutex);
        requested = text;
    }
    void update_text(modem::Transmitter &tx) {
        std::lock_guard<std::mutex> lock(mutex);
        if (requested) {
            tx.request(*requested);
            requested.reset();
        }
    }
#ifdef SDR_GUI
    Trace tx{false}, rx{true};
#endif
};

bool run_radio(const Options &options, Monitor &monitor);
bool read_pcm(const char *path, const Options &options, Monitor &monitor);
bool simulate_transfer(const Options &options, Monitor &monitor);
#ifdef SDR_GUI
bool simulate_modem(const Options &options, Monitor &monitor);
int run_dashboard(Options options, bool autostart = false);
#endif

} // namespace sdr
