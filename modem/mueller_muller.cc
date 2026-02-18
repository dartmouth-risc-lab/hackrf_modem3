#include "modem/mueller_muller.h"
#include <cmath>
#include <algorithm>

MuellerMuller::MuellerMuller(int sps_, int max_syms_, float gain_)
    : sps(sps_), max_syms(max_syms_), gain(gain_), mu(0.0f),
      last_sym(0.0f, 0.0f), last_dec(0.0f, 0.0f) {}

std::complex<float> MuellerMuller::interp_linear(const std::vector<std::complex<float>>& x, float t) {
    // t is in [0, N-1], fractional allowed.
    int i = (int)std::floor(t);
    float frac = t - i;
    if (i < 0) return x.front();
    if (i + 1 >= (int)x.size()) return x.back();
    return x[i] * (1.0f - frac) + x[i + 1] * frac;
}

std::complex<float> MuellerMuller::slicer_bpsk(const std::complex<float>& x) {
    // hard decision on I
    return (x.real() >= 0.0f) ? std::complex<float>(+1.0f, 0.0f)
                              : std::complex<float>(-1.0f, 0.0f);
}

std::vector<std::complex<float>> MuellerMuller::process(const std::vector<std::complex<float>>& in) {
    std::vector<std::complex<float>> out;
    if (in.size() < (size_t)sps + 2) return out;

    out.reserve(std::min((size_t)max_syms, in.size() / (size_t)sps));

    // We walk through samples with a fractional timing mu.
    // Use a nominal step of sps samples per symbol.
    float t = mu; // current time in samples
    int produced = 0;

    // Start far enough in so interpolation is safe.
    const float t_max = (float)(in.size() - 2);

    while (t < t_max && produced < max_syms) {
        auto sym = interp_linear(in, t);
        auto dec = slicer_bpsk(sym);

        // Mueller & Muller timing error:
        // e = Re{ (d_k - d_{k-1}) * conj(y_k) }  OR common variant:
        // e = (d_{k-1}.real())*(y_k.real() - y_{k-1}.real())
        // We'll use a stable real-only BPSK form:
        float e = (last_dec.real() * sym.real()) - (dec.real() * last_sym.real());

        // Update timing (mu). Sign/gain tuned empirically.
        t += (float)sps + gain * e;
        
        out.push_back(sym);

        last_sym = sym;
        last_dec = dec;
        produced++;
    }

    // keep fractional remainder for next call (0..sps)
    mu = std::fmod(t, (float)sps);
    if (mu < 0) mu += (float)sps;

    return out;
}
