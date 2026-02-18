// Robust TX for HackRF with longer preamble and fixed 256B inner payload.
// Derived from tx_test_robust sketch; builds a looped waveform and streams it via HackRF.

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <complex>
#include <csignal>
#include <cstdlib>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <iterator>
#include <random>
#include <string>
#include <thread>
#include <vector>

#include <libhackrf/hackrf.h>

#include "modem/modulator.h"

static volatile bool stop_tx = false;
static std::vector<std::complex<float>> tx_waveform;
static std::atomic<size_t> tx_index(0);

// Scale is IMPORTANT: clipping ruins CRC
static float g_scale = 0.60f;

static int tx_callback(hackrf_transfer* transfer) {
    auto* buf = reinterpret_cast<int8_t*>(transfer->buffer);
    const size_t bytes = static_cast<size_t>(transfer->valid_length);
    const size_t samples_needed = bytes / 2;

    size_t local_index = tx_index.load(std::memory_order_relaxed);
    const size_t waveform_size = tx_waveform.size();
    if (waveform_size == 0) return 0;

    for (size_t i = 0; i < samples_needed; ++i) {
        if (local_index >= waveform_size) local_index = 0;

        float i_f = tx_waveform[local_index].real() * g_scale;
        float q_f = tx_waveform[local_index].imag() * g_scale;

        const float ic = std::max(-1.0f, std::min(1.0f, i_f));
        const float qc = std::max(-1.0f, std::min(1.0f, q_f));

        buf[2 * i]     = static_cast<int8_t>(std::lrint(ic * 127.0f));
        buf[2 * i + 1] = static_cast<int8_t>(std::lrint(qc * 127.0f));

        ++local_index;
    }

    tx_index.store(local_index, std::memory_order_relaxed);
    return 0;
}

static void sigint_handler(int) { stop_tx = true; }

// -------- Helpers (same as your TX) --------
static std::vector<uint8_t> bytes_to_bits_msb_first(const std::vector<uint8_t>& bytes) {
    std::vector<uint8_t> bits;
    bits.reserve(bytes.size() * 8);
    for (uint8_t b : bytes) {
        for (int i = 7; i >= 0; --i) bits.push_back((b >> i) & 1u);
    }
    return bits;
}

static void append_u16_be_bits(std::vector<uint8_t>& out_bits, uint16_t v) {
    for (int i = 15; i >= 0; --i) out_bits.push_back((v >> i) & 1u);
}

static uint16_t crc16_ccitt_false(const std::vector<uint8_t>& bytes) {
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

static std::vector<uint8_t> bits_to_bytes_msb_first(const std::vector<uint8_t>& bits) {
    std::vector<uint8_t> out;
    if (bits.empty()) return out;
    const size_t nbytes = (bits.size() + 7) / 8;
    out.assign(nbytes, 0);
    for (size_t i = 0; i < bits.size(); i++) {
        const size_t byte_idx = i / 8;
        const int bit_in_byte = 7 - static_cast<int>(i % 8);
        if (bits[i] & 1u) out[byte_idx] |= (1u << bit_in_byte);
    }
    return out;
}

static void print_bits_prefix(const std::vector<uint8_t>& b, size_t n = 64) {
    const size_t k = std::min(n, b.size());
    for (size_t i = 0; i < k; i++) std::cout << int(b[i]);
    if (b.size() > k) std::cout << "...";
}

// -------- Inner payload (256B) minimal TEXT --------
static constexpr uint8_t INNER_MAGIC0 = 'H';
static constexpr uint8_t INNER_MAGIC1 = '3';
static constexpr uint8_t INNER_VERSION = 1;
static constexpr size_t INNER_HEADER_SIZE = 16;
static constexpr size_t INNER_TOTAL_SIZE = 256;
static constexpr size_t INNER_DATA_MAX = INNER_TOTAL_SIZE - INNER_HEADER_SIZE;

enum class InnerType : uint8_t { TEXT = 1 };

static std::vector<uint8_t> build_inner_text(const std::string& msg) {
    std::vector<uint8_t> buf(INNER_TOTAL_SIZE, 0xAA);  // transition-rich filler
    buf[0] = INNER_MAGIC0;
    buf[1] = INNER_MAGIC1;
    buf[2] = INNER_VERSION;
    buf[3] = static_cast<uint8_t>(InnerType::TEXT);

    // file_id/chunk/total = 0
    buf[4] = buf[5] = buf[6] = buf[7] = buf[8] = buf[9] = 0;

    const uint16_t dl = static_cast<uint16_t>(std::min<size_t>(INNER_DATA_MAX, msg.size()));
    buf[10] = static_cast<uint8_t>((dl >> 8) & 0xFF);
    buf[11] = static_cast<uint8_t>(dl & 0xFF);

    // reserved
    buf[12] = buf[13] = buf[14] = buf[15] = 0;

    std::copy_n(msg.begin(), dl, buf.begin() + INNER_HEADER_SIZE);
    return buf;
}

// -------- Preamble: default pn127 x2 (robust) --------
static std::vector<uint8_t> preamble_mseq(int order, uint32_t poly_mask, uint32_t seed) {
    const int L = (1 << order) - 1;
    uint32_t reg = seed & ((1u << order) - 1u);
    if (reg == 0) reg = 1;

    std::vector<uint8_t> out;
    out.reserve(static_cast<size_t>(L));

    for (int i = 0; i < L; i++) {
        const uint8_t bit = reg & 1u;
        out.push_back(bit);

        const uint32_t x = reg & poly_mask;
        const uint32_t fb = (__builtin_parity(x) ? 1u : 0u);

        reg >>= 1;
        reg |= (fb << (order - 1));
    }
    return out;
}

static std::vector<uint8_t> preamble_pn127_x2() {
    auto pn = preamble_mseq(7, /*poly_mask=*/0b0001001u, /*seed=*/0x5Fu);
    std::vector<uint8_t> out;
    out.reserve(pn.size() * 2);
    out.insert(out.end(), pn.begin(), pn.end());
    out.insert(out.end(), pn.begin(), pn.end());
    return out;
}

// Packet: [preamble][len_bits u16][seq u16][payload_bits][crc16 u16]
// CRC16 over: LEN/SEQ bytes + payload bytes
static std::vector<uint8_t> build_packet_bits_crc16_seq(const std::vector<uint8_t>& preamble_bits,
                                                        const std::vector<uint8_t>& payload_bits,
                                                        uint16_t seq) {
    const uint16_t len_bits = static_cast<uint16_t>(payload_bits.size());
    const std::vector<uint8_t> hdr_bytes = {
        static_cast<uint8_t>((len_bits >> 8) & 0xFF),
        static_cast<uint8_t>(len_bits & 0xFF),
        static_cast<uint8_t>((seq >> 8) & 0xFF),
        static_cast<uint8_t>(seq & 0xFF)
    };

    const std::vector<uint8_t> payload_bytes = bits_to_bytes_msb_first(payload_bits);

    std::vector<uint8_t> crc_input;
    crc_input.reserve(hdr_bytes.size() + payload_bytes.size());
    crc_input.insert(crc_input.end(), hdr_bytes.begin(), hdr_bytes.end());
    crc_input.insert(crc_input.end(), payload_bytes.begin(), payload_bytes.end());

    const uint16_t crc = crc16_ccitt_false(crc_input);

    std::vector<uint8_t> pkt;
    pkt.reserve(preamble_bits.size() + 16 + 16 + payload_bits.size() + 16);

    pkt.insert(pkt.end(), preamble_bits.begin(), preamble_bits.end());
    append_u16_be_bits(pkt, len_bits);
    append_u16_be_bits(pkt, seq);
    pkt.insert(pkt.end(), payload_bits.begin(), payload_bits.end());
    append_u16_be_bits(pkt, crc);
    return pkt;
}

int main(int argc, char** argv) {
    // Defaults for robustness
    uint64_t freq_hz = 40000000ULL;     // 40 MHz
    uint32_t sample_rate = 2000000;     // 2 MS/s
    uint32_t txvga_gain = 47;           // stronger TX
    int sps = 8;
    double rolloff = 0.35;
    int span = 6;

    std::string msg = "hello from hackrf_modem3\n";
    int gap_ms = 40;
    int duration_s = 0;
    int repeat = 0;
    uint16_t seq_start = 0;
    int dev_index = -1;

    // CLI
    for (int i = 1; i < argc; i++) {
        const std::string a = argv[i];
        if (a.rfind("--freq_mhz=", 0) == 0) freq_hz = static_cast<uint64_t>(std::stod(a.substr(11)) * 1e6);
        else if (a.rfind("--sr=", 0) == 0) sample_rate = static_cast<uint32_t>(std::stoul(a.substr(5)));
        else if (a.rfind("--txvga=", 0) == 0) txvga_gain = static_cast<uint32_t>(std::stoul(a.substr(8)));
        else if (a.rfind("--scale=", 0) == 0) g_scale = std::stof(a.substr(8));
        else if (a.rfind("--gap_ms=", 0) == 0) gap_ms = std::stoi(a.substr(9));
        else if (a.rfind("--duration=", 0) == 0) duration_s = std::stoi(a.substr(11));
        else if (a.rfind("--repeat=", 0) == 0) repeat = std::stoi(a.substr(9));
        else if (a.rfind("--seq_start=", 0) == 0) seq_start = static_cast<uint16_t>(std::stoul(a.substr(12)));
        else if (a.rfind("--dev_index=", 0) == 0) dev_index = std::stoi(a.substr(12));
        else if (a.rfind("--msg=", 0) == 0) msg = a.substr(6);
    }

    std::cout << "[TX] freq=" << (freq_hz / 1e6)
              << "MHz sr=" << sample_rate
              << " txvga=" << txvga_gain
              << " scale=" << g_scale
              << " gap_ms=" << gap_ms
              << "\n";

    // preamble + payload
    const std::vector<uint8_t> preamble_bits = preamble_pn127_x2();  // strong
    const auto payload_bytes = build_inner_text(msg);                // fixed 256B
    const auto payload_bits = bytes_to_bits_msb_first(payload_bytes);

    std::cout << "[TX] preamble_bits=" << preamble_bits.size()
              << " preamble_prefix=";
    print_bits_prefix(preamble_bits, 64);
    std::cout << "\n";

    BPSKModulator mod(sps, rolloff, span);

    // Build waveform loop: repeat packets with seq incrementing
    std::vector<std::complex<float>> wf_all;

    const int K = (repeat > 0) ? repeat : 1024;
    uint32_t seq_counter = seq_start;

    for (int k = 0; k < K; k++) {
        const auto pkt_bits = build_packet_bits_crc16_seq(preamble_bits, payload_bits,
                                                          static_cast<uint16_t>(seq_counter++));
        auto wf = mod.modulate(pkt_bits);
        if (wf.empty()) {
            std::cerr << "empty wf\n";
            return EXIT_FAILURE;
        }

        if (gap_ms > 0) {
            const size_t gap_samps = static_cast<size_t>((sample_rate * static_cast<uint64_t>(gap_ms)) / 1000ULL);
            wf.insert(wf.end(), gap_samps, std::complex<float>(0.0f, 0.0f));
        }
        wf_all.insert(wf_all.end(), wf.begin(), wf.end());
    }

    tx_waveform = std::move(wf_all);
    tx_index.store(0);

    if (hackrf_init() != HACKRF_SUCCESS) {
        std::cerr << "hackrf_init failed\n";
        return EXIT_FAILURE;
    }

    hackrf_device_list_t* list = hackrf_device_list();
    if (!list || list->devicecount == 0) {
        std::cerr << "No HackRF devices found.\n";
        hackrf_exit();
        return EXIT_FAILURE;
    }

    hackrf_device* device = nullptr;
    const int target_index = (dev_index >= 0) ? dev_index : ((list->devicecount > 1) ? 1 : 0);

    if (hackrf_device_list_open(list, target_index, &device) != HACKRF_SUCCESS) {
        std::cerr << "Failed to open HackRF device " << target_index << "\n";
        hackrf_device_list_free(list);
        hackrf_exit();
        return EXIT_FAILURE;
    }

    hackrf_set_sample_rate(device, sample_rate);
    hackrf_set_freq(device, freq_hz);
    hackrf_set_txvga_gain(device, txvga_gain);

    std::signal(SIGINT, sigint_handler);

    if (hackrf_start_tx(device, tx_callback, nullptr) != HACKRF_SUCCESS) {
        std::cerr << "hackrf_start_tx failed\n";
        hackrf_close(device);
        hackrf_device_list_free(list);
        hackrf_exit();
        return EXIT_FAILURE;
    }

    std::cout << "[TX] Transmitting...\n";

    if (duration_s > 0) {
        const auto t0 = std::chrono::steady_clock::now();
        while (!stop_tx) {
            const auto now = std::chrono::steady_clock::now();
            if (std::chrono::duration<double>(now - t0).count() >= static_cast<double>(duration_s)) break;
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
        }
    } else {
        while (!stop_tx) std::this_thread::sleep_for(std::chrono::milliseconds(200));
    }

    hackrf_stop_tx(device);
    hackrf_close(device);
    hackrf_device_list_free(list);
    hackrf_exit();
    std::cout << "[TX] stopped\n";
    return 0;
}
