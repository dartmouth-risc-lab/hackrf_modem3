// src/rx_robust.cc
// Robust RX viewer/decoder for PN127x2 + 256B payload frames.
// Updated for Optical/Laser links:
//  - Software AGC to handle fading/scintillation
//  - High MM Gain for clock jitter
//  - Heartbeat status prints
//  - Correct argument parsing for gains

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <complex>
#include <csignal>
#include <cstdint>
#include <cstdlib>
#include <cctype>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include <libhackrf/hackrf.h>
#include <liquid/liquid.h>

#include "modem/mueller_muller.h"
#include "modem/costas_loop.h"

// ---------- Helpers ----------
static uint16_t crc16_ccitt_false(const std::vector<uint8_t>& bytes)
{
    uint16_t crc = 0xFFFFu;
    for (uint8_t b : bytes) {
        crc ^= static_cast<uint16_t>(b) << 8;
        for (int i = 0; i < 8; i++) {
            if (crc & 0x8000u) crc = static_cast<uint16_t>((crc << 1) ^ 0x1021u);
            else               crc = static_cast<uint16_t>(crc << 1);
        }
    }
    return crc;
}

static bool bits_to_u16_be(const std::vector<uint8_t>& bits, size_t start, uint16_t& out)
{
    if (start + 16 > bits.size()) return false;
    uint16_t v = 0;
    for (int i = 0; i < 16; i++) v = static_cast<uint16_t>((v << 1) | (bits[start + i] & 1u));
    out = v;
    return true;
}

static std::vector<uint8_t> pack_bits_to_bytes_msb_first(const std::vector<uint8_t>& bits,
                                                         size_t start, size_t nbits)
{
    std::vector<uint8_t> out;
    out.reserve((nbits + 7) / 8);
    uint8_t cur = 0;
    int k = 0;
    for (size_t i = 0; i < nbits; i++) {
        cur = static_cast<uint8_t>((cur << 1) | (bits[start + i] & 1u));
        k++;
        if (k == 8) { out.push_back(cur); cur = 0; k = 0; }
    }
    if (k != 0) { cur <<= (8 - k); out.push_back(cur); }
    return out;
}

static void invert_bits_inplace(std::vector<uint8_t>& bits)
{
    for (auto &b : bits) b ^= 1u;
}

static std::vector<uint8_t> hard_slice_bits(const std::vector<std::complex<float>>& syms)
{
    std::vector<uint8_t> bits;
    bits.reserve(syms.size());
    for (auto &s : syms) bits.push_back((s.real() < 0) ? 1 : 0);
    return bits;
}

static std::vector<uint8_t> differential_decode(const std::vector<uint8_t>& dbits)
{
    std::vector<uint8_t> out;
    out.reserve(dbits.size());
    uint8_t prev = 0;
    for (auto d : dbits) {
        uint8_t b = static_cast<uint8_t>((d ^ prev) & 1u);
        out.push_back(b);
        prev = d;
    }
    return out;
}

static float correlate_bits_signed(const std::vector<uint8_t>& seq,
                                   const std::vector<uint8_t>& bits,
                                   size_t start)
{
    if (start + seq.size() > bits.size()) return 0.0f;
    int acc = 0;
    for (size_t i = 0; i < seq.size(); i++) {
        int expected = seq[i] ? 1 : -1;
        int got      = bits[start + i] ? 1 : -1;
        acc += expected * got;
    }
    return float(acc) / float(seq.size());
}

static std::vector<uint8_t> preamble_mseq(int order, uint32_t poly_mask, uint32_t seed)
{
    const int L = (1 << order) - 1;
    uint32_t reg = seed & ((1u << order) - 1u);
    if (reg == 0) reg = 1;

    std::vector<uint8_t> out;
    out.reserve((size_t)L);

    for (int i = 0; i < L; i++) {
        uint8_t bit = reg & 1u;
        out.push_back(bit);
        uint32_t x = reg & poly_mask;
        uint32_t fb = (__builtin_parity(x) ? 1u : 0u);
        reg >>= 1;
        reg |= (fb << (order - 1));
    }
    return out;
}

static std::vector<uint8_t> preamble_pn127_x2()
{
    auto pn = preamble_mseq(7, /*poly_mask=*/0b0001001u, /*seed=*/0x5Fu);
    std::vector<uint8_t> out;
    out.reserve(pn.size() * 2);
    out.insert(out.end(), pn.begin(), pn.end());
    out.insert(out.end(), pn.begin(), pn.end());
    return out;
}

// ---------- Frame decode (fixed 256B payload bits) ----------
struct FrameResult {
    bool have_full = false;
    bool len_sane = false;
    bool crc_ok = false;
    uint16_t payload_len_bits = 0;
    uint16_t seq = 0;
    uint16_t rx_crc16 = 0;
    uint16_t calc_crc16 = 0;
    std::vector<uint8_t> payload_bytes;
};

static FrameResult try_decode_frame_crc16_seq_fixedlen(const std::vector<uint8_t>& bits,
                                                       size_t preamble_len_bits,
                                                       uint16_t expect_len_bits)
{
    FrameResult R;
    size_t len_off = preamble_len_bits;

    uint16_t payload_len_bits = 0;
    if (!bits_to_u16_be(bits, len_off, payload_len_bits)) return R;

    uint16_t seq = 0;
    if (!bits_to_u16_be(bits, len_off + 16, seq)) return R;

    R.payload_len_bits = payload_len_bits;
    R.seq = seq;

    if ((payload_len_bits % 8) != 0) return R;
    if (payload_len_bits != expect_len_bits) return R;
    R.len_sane = true;

    size_t payload_off = len_off + 32;
    size_t crc_off = payload_off + payload_len_bits;
    if (crc_off + 16 > bits.size()) return R;
    R.have_full = true;

    auto payload_bytes = pack_bits_to_bytes_msb_first(bits, payload_off, payload_len_bits);
    R.payload_bytes = payload_bytes;

    std::vector<uint8_t> crc_input;
    crc_input.reserve(4 + payload_bytes.size());
    crc_input.push_back(static_cast<uint8_t>((payload_len_bits >> 8) & 0xFF));
    crc_input.push_back(static_cast<uint8_t>(payload_len_bits & 0xFF));
    crc_input.push_back(static_cast<uint8_t>((seq >> 8) & 0xFF));
    crc_input.push_back(static_cast<uint8_t>(seq & 0xFF));
    crc_input.insert(crc_input.end(), payload_bytes.begin(), payload_bytes.end());

    R.calc_crc16 = crc16_ccitt_false(crc_input);

    uint16_t rxcrc = 0;
    if (!bits_to_u16_be(bits, crc_off, rxcrc)) return R;
    R.rx_crc16 = rxcrc;

    R.crc_ok = (rxcrc == R.calc_crc16);
    return R;
}

// ---------- RX plumbing ----------
static volatile bool stop_rx = false;
static hackrf_device* g_device = nullptr;

static std::vector<std::complex<float>> rx_buffer;
static std::mutex rx_mutex;

static bool use_mm = true;
static bool use_liquid = false;
static bool print_ascii = true;
static bool no_gate = false;

static void sigint_handler(int)
{
    stop_rx = true;
    if (g_device) hackrf_stop_rx(g_device);
}

static int rx_callback(hackrf_transfer* transfer)
{
    int8_t* buf = reinterpret_cast<int8_t*>(transfer->buffer);
    size_t samples = transfer->valid_length / 2;

    std::lock_guard<std::mutex> lock(rx_mutex);
    rx_buffer.reserve(rx_buffer.size() + samples);
    for (size_t i = 0; i < samples; i++) {
        float i_f = buf[2 * i] / 127.0f;
        float q_f = buf[2 * i + 1] / 127.0f;
        rx_buffer.emplace_back(i_f, q_f);
    }
    return 0;
}

// ---------- Main ----------
int main(int argc, char** argv)
{
    uint64_t freq_hz = 40000000ULL; // 40 MHz
    uint32_t sample_rate = 2000000;
    unsigned int sps = 8;

    // Gain Defaults (Higher for Optical)
    int lna_gain = 32;
    int vga_gain = 42; 

    // “best chance” knobs
    float corr_thresh_abs = 0.60f;
    int delta_span = 400;

    float costas_bw = 0.05f;   // Increased for jitter
    float costas_damp = 0.707f;
    float mm_gain = 0.05f;     // Increased for jitter

    uint16_t EXPECT_LEN_BITS = 256u * 8u;

    // Argument Parsing (ADDED VGA/LNA support)
    for (int i = 1; i < argc; i++) {
        std::string a = argv[i];
        if (a == "--liquid") use_liquid = true, use_mm = false;
        else if (a == "--decim") use_liquid = false, use_mm = false;
        else if (a == "--mm") use_mm = true, use_liquid = false;
        else if (a == "--no_gate") no_gate = true;
        else if (a.rfind("--freq_mhz=", 0) == 0) freq_hz = (uint64_t)(std::stod(a.substr(11)) * 1e6);
        else if (a.rfind("--corr=", 0) == 0) corr_thresh_abs = std::stof(a.substr(7));
        else if (a.rfind("--delta=", 0) == 0) delta_span = std::stoi(a.substr(8));
        else if (a.rfind("--costas_bw=", 0) == 0) costas_bw = std::stof(a.substr(12));
        else if (a.rfind("--mm_gain=", 0) == 0) mm_gain = std::stof(a.substr(10));
        else if (a.rfind("--vga=", 0) == 0) vga_gain = std::stoi(a.substr(6));
        else if (a.rfind("--lna=", 0) == 0) lna_gain = std::stoi(a.substr(6));
    }

    std::vector<uint8_t> preamble = preamble_pn127_x2();

    if (hackrf_init() != HACKRF_SUCCESS) return 1;
    hackrf_device_list_t* list = hackrf_device_list();
    if (!list || list->devicecount == 0) return 1;
    if (hackrf_device_list_open(list, 0, &g_device) != HACKRF_SUCCESS) return 1;

    hackrf_set_sample_rate(g_device, sample_rate);
    hackrf_set_freq(g_device, freq_hz);
    hackrf_set_lna_gain(g_device, lna_gain);
    hackrf_set_vga_gain(g_device, vga_gain);

    std::signal(SIGINT, sigint_handler);
    if (hackrf_start_rx(g_device, rx_callback, nullptr) != HACKRF_SUCCESS) return 1;

    MuellerMuller mm((int)sps, 256, mm_gain);
    CostasLoop costas(costas_bw, costas_damp);

    size_t last_processed = 0;

    const size_t FRAME_BITS = preamble.size() + 32 + (size_t)EXPECT_LEN_BITS + 16;
    const size_t KEEP_SYMBOLS = FRAME_BITS + 4096;
    const size_t KEEP_SAMPS = KEEP_SYMBOLS * sps;

    std::cout << "[RX] freq=" << (freq_hz/1e6) << "MHz sr=" << sample_rate
              << " vga=" << vga_gain << " lna=" << lna_gain
              << " mode=" << (use_liquid ? "liquid" : (use_mm ? "mm" : "decim"))
              << " corr=" << corr_thresh_abs
              << " delta=" << delta_span
              << " preamble_bits=" << preamble.size()
              << "\n";

    auto last_stats_time = std::chrono::steady_clock::now();
    uint64_t total_hits = 0;
    uint64_t total_pkts = 0;

    while (!stop_rx) {
        std::this_thread::sleep_for(std::chrono::milliseconds(150));

        std::vector<std::complex<float>> new_samples;
        {
            std::lock_guard<std::mutex> lock(rx_mutex);
            if (rx_buffer.size() <= last_processed + sps * 200) continue;
            new_samples.assign(rx_buffer.begin() + last_processed, rx_buffer.end());
            last_processed = rx_buffer.size();

            if (rx_buffer.size() > KEEP_SAMPS) {
                size_t drop = rx_buffer.size() - KEEP_SAMPS;
                rx_buffer.erase(rx_buffer.begin(), rx_buffer.begin() + drop);
                if (last_processed >= drop) last_processed -= drop;
                else last_processed = 0;
            }
        }

        // --- SOFTWARE AGC (Normalized for MM/Costas) ---
        float chunk_pwr = 0.0f;
        for (const auto& s : new_samples) chunk_pwr += std::norm(s);
        chunk_pwr /= std::max<size_t>(1, new_samples.size());

        static float agc_pwr = 0.01f;
        const float agc_alpha = 0.10f; // Fast alpha for optical
        if (chunk_pwr > 0.000001f) {
            agc_pwr = (1.0f - agc_alpha) * agc_pwr + agc_alpha * chunk_pwr;
        }

        float scale = 1.0f / std::sqrt(agc_pwr);
        for (auto& s : new_samples) s *= scale;
        // -----------------------------------------------

        // Heartbeat stats every 1s
        auto now = std::chrono::steady_clock::now();
        if (std::chrono::duration<double>(now - last_stats_time).count() >= 1.0) {
            std::cout << "[STATUS] pwr=" << agc_pwr 
                      << " hits=" << total_hits << " pkts=" << total_pkts << "\n";
            last_stats_time = now;
        }

        // symbols
        std::vector<std::complex<float>> syms;
        if (use_mm) {
            syms = mm.process(new_samples);
        } else {
            for (size_t i = 0; i < new_samples.size(); i += sps) syms.push_back(new_samples[i]);
        }
        syms = costas.process(syms);
        if (syms.size() < FRAME_BITS + 200) continue;

        // Gate check (using pre-AGC power estimate)
        if (!no_gate) {
            if (agc_pwr < 0.0005f) continue; 
        }

        auto hard = hard_slice_bits(syms);
        auto bits = differential_decode(hard);

        struct Hit { size_t idx; float c; float a; };
        std::vector<Hit> hits;
        hits.reserve(2000);

        for (size_t i = 0; i + preamble.size() < bits.size(); i++) {
            float c = correlate_bits_signed(preamble, bits, i);
            float a = std::fabs(c);
            if (a >= corr_thresh_abs) hits.push_back({i, c, a});
        }

        if (hits.empty()) continue;
        
        // Deduplicate nearby hits
        std::sort(hits.begin(), hits.end(), [](auto& A, auto& B){ return A.a > B.a; });
        std::vector<Hit> unique_hits;
        for(auto &h : hits) {
             bool close = false;
             for(auto &u : unique_hits) {
                 if (std::abs((long)h.idx - (long)u.idx) < (long)preamble.size()/2) { close=true; break; }
             }
             if (!close) unique_hits.push_back(h);
             if (unique_hits.size() > 10) break;
        }

        for (auto &h : unique_hits) {
            long base = (long)h.idx;
            total_hits++;

            for (int d = -delta_span; d <= delta_span; d++) {
                long start = base + d;
                if (start < 0) continue;
                if ((size_t)start + FRAME_BITS > hard.size()) continue;

                // frame window in HARD bits
                std::vector<uint8_t> hard_frame(hard.begin() + start, hard.begin() + start + FRAME_BITS);

                for (int pol = 0; pol < 2; pol++) {
                    std::vector<uint8_t> hf = hard_frame;
                    if (pol == 1) invert_bits_inplace(hf);

                    auto frame_bits = differential_decode(hf);

                    // Quick preamble re-check
                    float c0 = correlate_bits_signed(preamble, frame_bits, 0);
                    if (std::fabs(c0) < (corr_thresh_abs - 0.10f)) continue;

                    auto R = try_decode_frame_crc16_seq_fixedlen(frame_bits, preamble.size(), EXPECT_LEN_BITS);
                    if (!R.len_sane || !R.have_full) continue;
                    if (!R.crc_ok) continue;

                    total_pkts++;
                    std::cout << "[PKT] PASS seq=" << R.seq
                              << " pol=" << pol
                              << " start=" << start
                              << " corr=" << h.a
                              << "\n";

                    if (print_ascii &&
                        R.payload_bytes.size() == 256 &&
                        R.payload_bytes[0] == 'H' && R.payload_bytes[1] == '3')
                    {
                        uint16_t dl = (uint16_t)((R.payload_bytes[10] << 8) | R.payload_bytes[11]);
                        dl = std::min<uint16_t>(dl, 240);
                        std::string text;
                        for (uint16_t i = 0; i < dl; i++) {
                            char c = (char)R.payload_bytes[16 + i];
                            if (c == '\n') { text.push_back('\n'); continue; }
                            if (c >= 32 && c <= 126) text.push_back(c);
                            else text.push_back('.');
                        }
                        std::cout << "[ASCII] " << text << "\n";
                    }
                    goto next_chunk; // break out of all loops for this chunk
                }
            }
        }
        next_chunk:;
    }

    hackrf_close(g_device);
    hackrf_device_list_free(list);
    hackrf_exit();
    std::cout << "[RX] stopped\n";
    return 0;
}