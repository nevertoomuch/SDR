#include "dsp.hpp"

#include "file.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace sdr {

void fft(std::vector<IQ>& a) {
    const size_t n=a.size();
    for (size_t i=1,j=0;i<n;++i) {
        size_t bit=n>>1;
        for (;j&bit;bit>>=1) j^=bit;
        j^=bit;
        if(i<j) std::swap(a[i],a[j]);
    }
    for(size_t len=2;len<=n;len<<=1) {
        const IQ wlen=std::polar(1.0,-2*3.14159265358979323846/len);
        for(size_t i=0;i<n;i+=len) {
            IQ w(1,0);
            for(size_t j=0;j<len/2;++j) {
                const IQ u=a[i+j],v=a[i+j+len/2]*w;
                a[i+j]=u+v;a[i+j+len/2]=u-v;w*=wlen;
            }
        }
    }
}


namespace {
struct Gardner {
    IQ filtered{}, symbol{};
    double next = SPS - 1, error = 0;

    bool push(IQ x);

private:
    IQ interpolate(double t) const;

    std::array<IQ, SPS> history{};
    std::array<IQ, 4 * SPS> ring{};
    IQ previous{};
    std::size_t index = 0;
    double last = 0;
    bool started = false;
};

IQ Gardner::interpolate(double t) const {
    const auto i = static_cast<size_t>(t);
    const double fraction = t - i;
    return ring[i % ring.size()] * (1 - fraction)
         + ring[(i + 1) % ring.size()] * fraction;
}

bool Gardner::push(IQ x) {
    filtered += x - history[index % SPS];
    history[index % SPS] = x;
    ring[index % ring.size()] = filtered;
    if (static_cast<double>(index++) < std::ceil(next)) return false;
    symbol = interpolate(next) / 32768.0;
    if (started) {
        const IQ midpoint = interpolate((last + next) / 2) / 32768.0;
        error = std::real(std::conj(midpoint) * (symbol - previous));
    }
    started = true;
    previous = symbol;
    last = next;
    next += SPS - std::clamp(0.02 * error, -0.5, 0.5);
    return true;
}

}

bool export_symbols(const char *path) {
    File input(std::fopen(path, "rb"));
    if (!input) { std::perror(path); return false; }
    try {
        SymbolFile output;
        Gardner sync;
        std::array<int16_t, 8192> iq{};
        while (size_t bytes = std::fread(iq.data(), 1, sizeof iq, input.get())) {
            if (bytes % (2 * sizeof(int16_t))) throw std::runtime_error("Неполная пара I/Q");
            for (size_t i = 0; i < bytes / sizeof(int16_t); i += 2) {
                if (sync.push(IQ(iq[i], iq[i + 1])))
                    std::fprintf(output.get(), "%.9g %.9g\n", sync.symbol.real(), sync.symbol.imag());
            }
        }
        if (std::ferror(input.get())) throw std::runtime_error("Ошибка чтения PCM");
        output.save();
        return true;
    } catch (const std::exception &e) {
        std::fprintf(stderr, "%s\n", e.what());
        return false;
    }
}

}
