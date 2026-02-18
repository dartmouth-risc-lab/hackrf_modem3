#include "modem/costas_loop.h"
#include <cmath>

void CostasLoop::update_gains() {
    float denom = 1.0f + 2.0f * damping * loop_bw + loop_bw * loop_bw;
    alpha = (4 * damping * loop_bw) / denom;
    beta  = (4 * loop_bw * loop_bw) / denom;
}

std::vector<std::complex<float>> CostasLoop::process(const std::vector<std::complex<float>>& in) {
    std::vector<std::complex<float>> out;
    out.reserve(in.size());

    for (auto s : in) {
        std::complex<float> rot = s * std::exp(std::complex<float>(0, -phase));
        out.push_back(rot);

        float err = rot.imag() * (rot.real() >= 0 ? 1.0f : -1.0f);

        freq += beta * err;
        phase += freq + alpha * err;

        if (phase > M_PI)  phase -= 2 * M_PI;
        if (phase < -M_PI) phase += 2 * M_PI;
    }
    return out;
}
