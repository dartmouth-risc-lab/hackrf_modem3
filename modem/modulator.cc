#include "modem/modulator.h"
#include <cmath>
#include <algorithm>

static inline double sinc(double x) {
    if (std::abs(x) < 1e-12) return 1.0;
    return std::sin(M_PI * x) / (M_PI * x);
}

// Root-raised-cosine impulse response (time-domain), normalized later.
static double rrc_impulse(double t, double a) {
    // Standard RRC formula with special cases.
    const double eps = 1e-8;

    if (std::abs(t) < eps) {
        // t = 0
        return (1.0 + a * (4.0 / M_PI - 1.0));
    }

    double at = 4.0 * a * t;
    if (std::abs(std::abs(at) - 1.0) < eps) {
        // t = ±1/(4a)
        double term1 = (a / std::sqrt(2.0)) *
            ((1.0 + 2.0 / M_PI) * std::sin(M_PI / (4.0 * a)) +
             (1.0 - 2.0 / M_PI) * std::cos(M_PI / (4.0 * a)));
        return term1;
    }

    double num = std::sin(M_PI * t * (1.0 - a)) + at * std::cos(M_PI * t * (1.0 + a));
    double den = M_PI * t * (1.0 - at * at);
    return num / den;
}

BPSKModulator::BPSKModulator(int sps_, double alpha_, int span_)
    : sps(sps_), alpha(alpha_), span(span_) {
    generate_rrc();
}

std::vector<uint8_t> BPSKModulator::differential_encode(const std::vector<uint8_t>& bits) {
    std::vector<uint8_t> out;
    out.reserve(bits.size());
    uint8_t prev = 0;
    for (auto b : bits) {
        uint8_t d = (b ^ prev) & 1u;
        out.push_back(d);
        prev = d;
    }
    return out;
}

void BPSKModulator::generate_rrc() {
    // taps length = span*sps*2 + 1 (symmetric)
    int ntaps = 2 * span * sps + 1;
    rrc_taps.assign(ntaps, 0.0);

    int mid = ntaps / 2;
    for (int i = 0; i < ntaps; i++) {
        double t = (i - mid) / double(sps);
        rrc_taps[i] = rrc_impulse(t, alpha);
    }

    // Normalize energy-ish (sum taps) to 1.0 for stable amplitude
    double sum = 0.0;
    for (double v : rrc_taps) sum += v;
    if (std::abs(sum) > 1e-12) {
        for (double &v : rrc_taps) v /= sum;
    }
}

std::vector<std::complex<float>> BPSKModulator::modulate(const std::vector<uint8_t>& bits) {
    if (bits.empty()) return {};

    auto dbits = differential_encode(bits);
    //auto dbits = bits;

    // Map to NRZ symbols: 0 -> +1, 1 -> -1
    std::vector<double> sym;
    sym.reserve(dbits.size());
    for (auto b : dbits) sym.push_back(b ? -1.0 : +1.0);

    // Upsample by sps (zero stuffing)
    std::vector<double> up(sym.size() * sps, 0.0);
    for (size_t k = 0; k < sym.size(); k++) {
        up[k * sps] = sym[k];
    }

    // Convolve with RRC taps
    std::vector<std::complex<float>> y(up.size(), {0.0f, 0.0f});
    int ntaps = (int)rrc_taps.size();
    int mid = ntaps / 2;

    for (size_t n = 0; n < up.size(); n++) {
        double acc = 0.0;
        for (int i = 0; i < ntaps; i++) {
            int idx = (int)n - (i - mid);
            if (idx >= 0 && idx < (int)up.size()) {
                acc += up[idx] * rrc_taps[i];
            }
        }
        y[n] = std::complex<float>((float)acc, 0.0f);
    }

    return y;
}
