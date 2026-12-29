#include "radio.hpp"

#include <atomic>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>

namespace {

static_assert(std::atomic<bool>::is_always_lock_free);
void on_signal(int) { sdr::interrupted = true; }

bool parse(int argc, char **argv, sdr::Options &o) {
    if (argc < 4 || std::strcmp(argv[2], "--freq") != 0) return false;
    std::string mode = argv[1], frequency = argv[3];
    if (mode == "tx" || mode == "Tx" || mode == "--tx") o.tx = true;
    else if (mode != "rx" && mode != "Rx" && mode != "--rx") return false;
    if (frequency == "2") o.frequency = 850e6;
    else if (frequency == "3") o.frequency = 840e6;
    else if (frequency != "1") return false;
    bool lab_text = false;
    for (int i = 4; i < argc; ++i) {
        std::string flag = argv[i];
        if (flag == "qpsk") o.qpsk = true;
        else if (flag == "bpsk") o.qpsk = false;
        else if (flag == "--gui") o.gui = true;
        else if (flag == "--pattern") o.pattern = true;
        else if (o.tx && flag == "--message" && i + 1 < argc) {
            lab_text = true;
            o.message = argv[++i];
        }
        else if (flag == "--uri" && i + 1 < argc) o.uri = argv[++i];
        else if (!o.tx && flag == "--skip" && i + 1 < argc) {
            const std::string skip = argv[++i];
            if (skip != "1" && skip != "2") return false;
            o.pilot_skip = skip == "1" ? 1 : 2;
        }
        else if (!o.e2e && i + 1 < argc && ((o.tx && (flag == "--text" || flag == "--send"))
                                         || (!o.tx && flag == "--receive"))) {
            o.e2e = true;
            if (!argv[++i][0]) return false;
            if (flag == "--text") o.message = argv[i];
            else if (flag == "--send") o.input = argv[i];
            else o.output = argv[i];
        } else return false;
    }
    return !o.uri.empty() && !(lab_text && (o.e2e || o.pattern)) && !(o.pattern && o.e2e)
        && !(o.e2e && o.qpsk);
}

}

int main(int argc, char **argv) {
    std::signal(SIGINT, on_signal);
    std::signal(SIGTERM, on_signal);
    if (argc == 4 && std::strcmp(argv[1], "--loopback") == 0) {
        sdr::Options opts;
        opts.input = argv[2];
        opts.output = argv[3];
        if (opts.input.empty() || opts.output.empty()) return EXIT_FAILURE;
        sdr::Monitor monitor(opts);
        return sdr::simulate_transfer(opts, monitor) ? EXIT_SUCCESS : EXIT_FAILURE;
    }
    if (argc == 3 && std::strcmp(argv[1], "--offline") == 0)
        return sdr::export_symbols(argv[2]) ? EXIT_SUCCESS : EXIT_FAILURE;

    if ((argc == 4 || argc == 5) && std::strcmp(argv[1], "--offline") == 0) {
        sdr::Options opts;
        opts.qpsk = std::strcmp(argv[3], "qpsk") == 0;
        if (!opts.qpsk && std::strcmp(argv[3], "bpsk")) return EXIT_FAILURE;
        opts.pattern = argc == 5;
        if (opts.pattern && std::strcmp(argv[4], "--pattern")) return EXIT_FAILURE;
        sdr::Monitor monitor(opts);
        return sdr::read_pcm(argv[2], opts, monitor) ? EXIT_SUCCESS : EXIT_FAILURE;
    }

    sdr::Options options;
#ifdef SDR_GUI
    const std::string mode = argc > 1 ? argv[1] : "demo";
    if (argc <= 2 && (mode == "demo" || mode == "rx" || mode == "tx" ||
                      mode == "--gui" || mode == "--e2e" || mode == "--e2e-demo")) {
        options.gui = true;
        options.demo = mode == "demo" || mode == "--e2e-demo";
        options.e2e = mode == "--e2e" || mode == "--e2e-demo";
        options.tx = mode == "tx";
        options.pattern = mode == "demo";
        options.noise = options.e2e ? 45 : 90;
        if (!options.e2e) options.message.clear();
        return sdr::run_dashboard(options);
    }
#endif
    if (!parse(argc, argv, options)) {
        std::fprintf(stderr,
#ifdef SDR_GUI
            "GUI: ./main [demo|rx|tx]  |  ./main --e2e-demo  |  ./main --e2e  |  ./main --gui\n"
#endif
            "%s Tx|Rx --freq 1|2|3 [bpsk|qpsk] [--gui] [--pattern | --message TEXT] [--uri URI]\n"
            "%s Tx --freq 1|2|3 (--text TEXT | --send FILE) [--uri URI] [--gui]\n"
            "%s Rx --freq 1|2|3 --receive FILE [--skip 1|2] [--uri URI] [--gui]\n"
            "%s --loopback INPUT OUTPUT\n"
            "%s --offline rx_recv.pcm bpsk|qpsk [--pattern]\n"
            "%s --offline rxdata.pcm\n1 = 800 MHz, 2 = 850 MHz, 3 = 840 MHz\n",
            argv[0], argv[0], argv[0], argv[0], argv[0], argv[0]);
        return EXIT_FAILURE;
    }
    if (options.gui) {
#ifdef SDR_GUI
        return sdr::run_dashboard(options, true);
#else
        std::fprintf(stderr, "Пересоберите программу с SDR_GUI\n");
        return EXIT_FAILURE;
#endif
    }
    sdr::Monitor monitor(options);
    return sdr::run_radio(options, monitor) ? EXIT_SUCCESS : EXIT_FAILURE;
}
