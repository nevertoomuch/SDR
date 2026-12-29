#include "modem.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

namespace sdr::modem {

static constexpr std::array<int, BARKER_SIZE> BARKER = {
    1, 1, 1, 1, 1, -1, -1, 1, 1, -1, 1, -1, 1
};
using TextFrame = std::array<uint8_t, FRAME_BYTES>;

static uint16_t crc16(const uint8_t* data, size_t count) {
    uint16_t crc = 0xffff;
    for (size_t i = 0; i < count; ++i) {
        crc ^= uint16_t(data[i]) << 8;
        for (int j = 0; j < 8; ++j)
            crc = uint16_t((crc << 1) ^ ((crc & 0x8000) ? 0x1021 : 0));
    }
    return crc;
}


static void whiten(TextFrame& frame) {
    uint32_t state = 0x6d2b79f5u;
    for (auto& b : frame) {
        state ^= state << 13;
        state ^= state >> 17;
        state ^= state << 5;
        b ^= uint8_t(state);
    }
}

bool valid_text(const std::string& s) {
    if (s.empty() || s.size() > TEXT_MAX) return false;
    for (size_t i=0; i<s.size();) {
        uint8_t c = uint8_t(s[i++]);
        if (c == 0) return false;
        if (c < 0x80) continue;
        if (c < 0xc2 || c > 0xf4) return false;
        int extra = c < 0xe0 ? 1 : c < 0xf0 ? 2 : 3;
        if (i + extra > s.size()) return false;
        uint8_t next = uint8_t(s[i]);
        if ((c==0xe0 && next<0xa0) || (c==0xed && next>=0xa0) ||
            (c==0xf0 && next<0x90) || (c==0xf4 && next>=0x90)) return false;
        while (extra--) if ((uint8_t(s[i++]) & 0xc0) != 0x80) return false;
    }
    return true;
}

static std::string encode_text(const std::string& text, uint16_t id) {
    if (!valid_text(text)) return {};
    TextFrame f{};
    f[0]='S'; f[1]='T'; f[2]=uint8_t(id >> 8); f[3]=uint8_t(id);
    f[4]=uint8_t(text.size());
    std::copy(text.begin(), text.end(), f.begin()+HEADER_BYTES);
    uint16_t crc = crc16(f.data(), HEADER_BYTES + text.size());
    f[FRAME_BYTES-2]=uint8_t(crc >> 8);
    f[FRAME_BYTES-1]=uint8_t(crc);
    whiten(f);
    std::string bits;
    bits.reserve(TEXT_BITS);
    for (auto b : f)
        for (int j=7; j>=0; --j) bits += char('0' + ((b >> j) & 1));
    return bits;
}

static bool decode_text(const std::string& bits, std::string& text, uint16_t& id) {
    if (bits.size() != TEXT_BITS) return false;
    TextFrame f{};
    for (size_t i=0; i<bits.size(); ++i)
        f[i/8] = uint8_t((f[i/8] << 1) | (bits[i] - '0'));
    whiten(f);
    size_t len = f[4];
    if (f[0]!='S' || f[1]!='T' || len==0 || len>TEXT_MAX) return false;
    uint16_t received = uint16_t(f[FRAME_BYTES-2] << 8 | f[FRAME_BYTES-1]);
    if (received != crc16(f.data(), HEADER_BYTES+len)) return false;
    std::string result(reinterpret_cast<const char*>(f.data()+HEADER_BYTES), len);
    if (!valid_text(result)) return false;
    text = std::move(result);
    id = uint16_t(f[2] << 8 | f[3]);
    return true;
}

std::string local_bits() {
    std::string bits;
    for (int b : TX_BITS) {
        bits += char('0' + b);
    }
    return bits;
}


size_t Mode::packet_samples() const {
    return modem::packet_samples(qpsk, !pattern);
}

Transmitter::Transmitter(Mode value, const std::string &text)
    : mode(value), length(value.packet_samples()) {
    if (!mode.pattern && !text.empty()) request(text);
    update();
}

void Transmitter::request(const std::string &text) {
    if (mode.pattern || (!text.empty() && !valid_text(text)))
        throw std::invalid_argument("Нужен корректный текст UTF-8 до 128 байт");
    pending = text;
    ++id;
    changed = true;
}

void Transmitter::update() {
    changed = false;
    const std::string payload = mode.pattern ? local_bits() : encode_text(pending, id);
    wave.clear();
    if (payload.empty()) return;
    std::vector<IQ> symbols;
    symbols.reserve(length / SPS);
    for (int sign : BARKER) symbols.emplace_back(sign, 0);
    for (size_t i = 0; i < payload.size(); i += mode.qpsk ? 2 : 1) {
        const double real = payload[i] == '1' ? 1 : -1;
        IQ z(real, 0);
        if (mode.qpsk) {
            const bool q = i + 1 < payload.size() && payload[i + 1] == '1';
            z = IQ(real, q ? 1 : -1) / std::sqrt(2.0);
        }
        symbols.push_back(z);
    }

    std::vector<IQ> upsampled((symbols.size() - 1) * SPS + 1);
    for (size_t i = 0; i < symbols.size(); ++i) upsampled[i * SPS] = symbols[i];

    std::array<double, SPS> h;
    h.fill(1.0);
    wave.assign(upsampled.size() + h.size() - 1, IQ{});
    for (size_t i = 0; i < upsampled.size(); ++i)
        for (size_t j = 0; j < h.size(); ++j)
            wave[i + j] += upsampled[i] * h[j];
}

void Transmitter::fill(int16_t *out, size_t count, double amplitude) {
    for (size_t i = 0; i < count; ++i) {
        if (pos == 0 && changed) update();
        const IQ z = pos < wave.size() ? wave[pos] * amplitude : IQ{};
        *out++ = int16_t(z.real());
        *out++ = int16_t(z.imag());
        if (++pos == 2 * length) pos = 0;
    }
}

static double estimate_coarse_cfo(const std::vector<IQ>& raw, bool qpsk) {
    const size_t count=std::min<size_t>(raw.size(),2048);
    if(count<4) return 0;
    const int m=qpsk?4:2;
    size_t nfft=1;while(nfft<4*count)nfft<<=1;
    double peak=0;
    for(size_t i=0;i<count;++i)peak=std::max(peak,std::abs(raw[i]));
    if(peak<1e-12)return 0;
    std::vector<IQ> spectrum(nfft);
    for(size_t i=0;i<count;++i) {
        const IQ x=raw[i]/peak;
        IQ v=x*x;
        if(qpsk) {
            v*=v;
            if(i>=static_cast<size_t>(BARKER_SIZE*SPS))v=-v;
        }
        const double hann=0.5-0.5*std::cos(2*CARRIER_PI*i/(count-1));
        spectrum[i]=v*hann;
    }
    fft(spectrum);
    size_t best=0;
    for(size_t i=1;i<nfft;++i)if(std::norm(spectrum[i])>std::norm(spectrum[best]))best=i;
    const double a=std::log(std::norm(spectrum[(best+nfft-1)%nfft])+1e-30);
    const double b=std::log(std::norm(spectrum[best])+1e-30);
    const double c=std::log(std::norm(spectrum[(best+1)%nfft])+1e-30);
    const double den=a-2*b+c;
    const double delta=den<-1e-12?std::clamp(0.5*(a-c)/den,-0.5,0.5):0.0;
    double bin=static_cast<double>(best)+delta;
    if(bin>=nfft/2.0)bin-=nfft;
    if(bin<-static_cast<double>(nfft)/2.0)bin+=nfft;
    return bin*FS/(nfft*m);
}


struct CostasLoop {
    double phase=0, omega=0, error=0;

    IQ step(IQ input, bool qpsk) {
        const IQ cur = input * IQ(std::cos(-phase), std::sin(-phase));
        const IQ dec = qpsk
            ? IQ(cur.real() >= 0 ? 1.0 : -1.0, cur.imag() >= 0 ? 1.0 : -1.0)
            : IQ(cur.real() >= 0 ? 1.0 : -1.0, 0.0);
        error = std::imag(cur * std::conj(dec));
        omega = std::clamp(omega + COSTAS_KI * error, -0.5, 0.5);
        phase += omega + COSTAS_KP * error;
        if (phase > CARRIER_PI) phase -= 2*CARRIER_PI;
        else if (phase < -CARRIER_PI) phase += 2*CARRIER_PI;
        return cur;
    }
};


struct Decoder::Impl {
    Sync sync;
    void reset(bool qpsk = false, bool text = false) {
        qpsk_ = qpsk;
        text_ = text;
        ns_ = symbol_count(qpsk, text);
        packet_ = packet_samples(qpsk, text);
        period_ = 2ull * packet_;
        pad_ = 3*SPS + (size_t)ns_/20;
        raw_.assign(6*period_ + 2*pad_, IQ{});
        count_ = 0; have_reported_ = false; last_start_ = 0;
        latest_ = Frame{};
        costas_ = {};
        previous_coarse_ = sync.coarse;
    }
    void feed(const int16_t* data, size_t n, FILE* symbol_file = nullptr) {
        for (size_t i = 0; i < n; ++i) {
            raw_[count_ % raw_.size()] = IQ(data[2*i], data[2*i+1]);
            ++count_;
            if (count_ >= 5*period_ + 2*pad_ && count_ % period_ == 0) {
                if (attempt_frame() && symbol_file)
                    for (const auto& z : latest_.synced_symbols) {
                        if (qpsk_) fprintf(symbol_file, "%lf %lf\n", z.real(), z.imag());
                        else fprintf(symbol_file, "%lf\n", z.real());
                    }
            }
        }
    }
    IQ at(size_t n) const { return raw_[n % raw_.size()]; }
    bool attempt_frame() {
        constexpr int kEvalFrames = 4;
        const size_t window = (kEvalFrames+1ull)*period_;
        const size_t base = count_-window;
        std::vector<double> power(window+1, 0.0);
        for (size_t j=0; j<window; ++j) power[j+1]=power[j]+std::norm(at(base+j));
        size_t best_shift=0; double best_ratio=0;
        for (size_t shift=0; shift<period_; ++shift) {
            double on=0, off=0;
            for (int k=0; k<kEvalFrames; ++k) {
                size_t a=shift+k*period_;
                on+=power[a+packet_]-power[a];
                off+=power[a+period_]-power[a+packet_];
            }
            double ratio=on/std::max(off,1.0);
            if (ratio>best_ratio) { best_ratio=ratio; best_shift=shift; }
        }
        if (best_ratio<3.0) return false;
        const size_t phase=(base+best_shift)%period_;
        const size_t end_limit=count_-packet_-pad_;
        if (end_limit<phase) return false;
        const size_t start=end_limit-(end_limit-phase)%period_;
        if (start<pad_ || count_-(start-pad_)>raw_.size()) return false;
        const size_t origin=start-pad_;
        const size_t length=packet_+2*pad_;
        if (origin+length>count_) return false;

        const bool coarse_enabled=sync.coarse;
        const bool fine_enabled=sync.costas;
        if (!fine_enabled || coarse_enabled != previous_coarse_) costas_ = {};
        previous_coarse_ = coarse_enabled;
        double cfo_hz=0;
        if(coarse_enabled) {
            const size_t n=std::min<size_t>(packet_,2048);
            std::vector<IQ> active(n);
            for(size_t j=0;j<n;++j)active[j]=at(start+j);
            cfo_hz=estimate_coarse_cfo(active,qpsk_);
        }
        const IQ rot_step=std::polar(1.0,-2*CARRIER_PI*cfo_hz/FS);
        IQ rot(1,0),acc{};
        std::array<IQ,SPS> hist{};
        std::vector<IQ> filtered(length);
        for(size_t j=0;j<length;++j) {
            const IQ z=at(origin+j)*rot;
            acc+=z-hist[j%SPS];hist[j%SPS]=z;
            filtered[j]=acc/(SPS*32768.0);
            rot*=rot_step;
            if((j+1)%1024==0)rot=std::polar(1.0,-2*CARRIER_PI*cfo_hz*(j+1)/FS);
        }
        auto interp=[&](double t) {
            if (t<0 || t>=length-1) return IQ{};
            size_t k=(size_t)std::floor(t); double f=t-k;
            return filtered[k]*(1-f)+filtered[k+1]*f;
        };

        auto barker_score = [&](double t0) {
            IQ corr{};
            double energy=0.0;
            for (int j=0; j<BARKER_SIZE; ++j) {
                const IQ z=interp(t0+j*SPS);
                corr+=z*static_cast<double>(BARKER[j]);
                energy+=std::norm(z);
            }
            return energy>1e-12 ? std::abs(corr)/std::sqrt(BARKER_SIZE*energy) : 0.0;
        };
        const double nominal_t=static_cast<double>(pad_)+SPS-1;
        const int radius=2*SPS;
        int best_delta=0;
        double best_corr=-1.0;
        for (int delta=-radius; delta<=radius; ++delta) {
            const double score=barker_score(nominal_t+delta);
            if (score>best_corr) { best_corr=score; best_delta=delta; }
        }
        if (best_corr<BARKER_THRESHOLD) return false;
        double first_t=nominal_t+best_delta;
        if (std::abs(best_delta)<radius) {
            for (int j=-10; j<=10; ++j) {
                const double candidate=nominal_t+best_delta+0.1*j;
                const double score=barker_score(candidate);
                if (score>best_corr) { best_corr=score; first_t=candidate; }
            }
        }
        const double corrected_start_d=static_cast<double>(origin)+first_t-(SPS-1);
        if (corrected_start_d<0) return false;
        const size_t corrected_start=static_cast<size_t>(std::llround(corrected_start_d));
        if (have_reported_ && corrected_start<=last_start_+packet_/2) return false;

        std::vector<IQ> all_symbols(BARKER_SIZE+ns_);
        double t=first_t, prev_t=t, integrator=0, e=0, strobe=0;
        IQ prev{};
        const bool timing = sync.gardner;
        for (int k=0;k<BARKER_SIZE+ns_;++k) {
            if (t<0 || t>=length-1) return false;
            IQ cur=interp(t);
            all_symbols[k]=cur;
            if (k>0) {
                IQ mid=interp((prev_t+t)*0.5);
                double norm=0.5*(std::norm(prev)+std::norm(cur));
                e=std::clamp(std::real((prev-cur)*std::conj(mid))/std::max(norm,1e-12),-2.0,2.0);
                if (timing) integrator=std::clamp(integrator+TIMING_KI*e,-0.05,0.05);
            }
            prev=cur;prev_t=t;
            strobe=std::fmod(origin+t,SPS);
            t+=SPS+(timing ? integrator+TIMING_KP*e : 0.0);
        }

        double initial_phase=0;
        if(fine_enabled) {
            IQ corr{};
            for(int k=0;k<BARKER_SIZE;++k)corr+=all_symbols[k]*static_cast<double>(BARKER[k]);
            initial_phase=std::arg(corr);
            costas_.phase=initial_phase;
            for(size_t k=0;k<all_symbols.size();++k)
                all_symbols[k]=costas_.step(all_symbols[k],qpsk_&&k>=static_cast<size_t>(BARKER_SIZE));
        }
        std::vector<IQ> symbols(all_symbols.begin()+BARKER_SIZE,all_symbols.end());
        Frame d;
        d.coarse_cfo_hz=cfo_hz;
        d.residual_cfo_hz=costas_.omega*(FS/SPS)/(2*CARRIER_PI);
        d.barker_correlation = best_corr;
        d.start_sample = corrected_start;
        d.on_off_ratio = best_ratio;
        d.barker_offset = first_t - nominal_t;
        d.phase_rad = costas_.phase;
        d.costas_error = costas_.error;
        d.barker_phase_deg = initial_phase * 180 / CARRIER_PI;
        d.timing_error=e;d.strobe_phase=strobe;
        d.synced_symbols=std::move(symbols);d.bits.reserve(bit_count(text_));
        auto add_bit=[&](int bit) {
            if (d.bits.size() >= size_t(bit_count(text_))) return;
            if (!text_ && bit!=TX_BITS[d.bits.size()]) ++d.errors_to_local_pattern;
            d.bits.push_back(char('0'+bit));
        };
        for (const auto& z : d.synced_symbols) {
            add_bit(z.real()>=0 ? 1:0);
            if (qpsk_) add_bit(z.imag()>=0 ? 1:0);
        }

        if (text_ && !decode_text(d.bits, d.message, d.message_id)) {
            ++latest_.rejected;
            return false;
        }
        d.rejected=latest_.rejected;
        d.frames=latest_.frames+1;
        latest_=std::move(d);have_reported_=true;last_start_=corrected_start;
        return true;
    }
    std::vector<IQ> raw_;
    bool qpsk_=false, text_=false;
    int ns_=0;
    size_t packet_=0,period_=0,pad_=0,count_=0,last_start_=0;
    bool have_reported_=false;
    CostasLoop costas_;
    bool previous_coarse_=false;
    Frame latest_;
};

Decoder::Decoder(Mode mode) : impl(std::make_unique<Impl>()) {
    impl->reset(mode.qpsk, !mode.pattern);
}
Decoder::~Decoder() = default;

void Decoder::discontinuity() {
    impl->count_ = 0;
    impl->have_reported_ = false;
    impl->costas_ = {};
}

void Decoder::feed(const int16_t *data, size_t n, Sync sync, FILE *symbols) {
    impl->sync = sync;
    impl->feed(data, n, symbols);
}

const Frame &Decoder::latest() const { return impl->latest_; }

}
