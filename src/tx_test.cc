// src/tx_test.cc
#include <iostream>
#include <vector>
#include <complex>
#include <csignal>
#include <atomic>
#include <thread>
#include <chrono>
#include <algorithm>
#include <cmath>
#include <cstring>
#include <cstdio>
#include <string>
#include <array>
#include <iterator>
#include <fstream>
#include <random>
#include <iomanip>

#include <libhackrf/hackrf.h>
#include "modem/modulator.h"

// ============================
// HackRF TX plumbing
// ============================

static volatile bool stop_tx = false;
static std::vector<std::complex<float>> tx_waveform;
static std::atomic<size_t> tx_index(0);

static int tx_callback(hackrf_transfer* transfer) {
    int8_t* buf = reinterpret_cast<int8_t*>(transfer->buffer);
    size_t samples_needed = transfer->valid_length / 2;
    size_t local_index = tx_index.load(std::memory_order_relaxed);
    
    if (tx_waveform.empty()) return 0;

    for (size_t i = 0; i < samples_needed; ++i) {
        if (local_index >= tx_waveform.size()) local_index = 0;

        // Map standard BPSK (-1.0 to 1.0) to Intensity (0.0 to 1.0)
        float s = tx_waveform[local_index].real();
        float intensity = (s + 1.0f) * 0.5f;

        buf[2*i]   = static_cast<int8_t>(std::lrint(intensity * 127.0f));
        buf[2*i+1] = 0; // Pure intensity modulation (Q=0)
        ++local_index;
    }
    tx_index.store(local_index, std::memory_order_relaxed);
    return 0;
}
static void sigint_handler(int) {
    stop_tx = true;
}

// ============================
// Helpers: bits/bytes + CRC16
// ============================

// Convert bytes -> bits (MSB-first per byte)
static std::vector<uint8_t> bytes_to_bits_msb_first(const std::vector<uint8_t>& bytes)
{
    std::vector<uint8_t> bits;
    bits.reserve(bytes.size() * 8);
    for (uint8_t b : bytes) {
        for (int i = 7; i >= 0; --i) bits.push_back((b >> i) & 1u);
    }
    return bits;
}

// Convert bits (MSB-first per byte) -> bytes
static std::vector<uint8_t> bits_to_bytes_msb_first(const std::vector<uint8_t>& bits)
{
    std::vector<uint8_t> out;
    if (bits.empty()) return out;

    size_t nbytes = (bits.size() + 7) / 8;
    out.assign(nbytes, 0);

    for (size_t i = 0; i < bits.size(); i++) {
        size_t byte_idx = i / 8;
        int bit_in_byte = 7 - static_cast<int>(i % 8);
        if (bits[i] & 1u) out[byte_idx] |= (1u << bit_in_byte);
    }
    return out;
}

// Append an unsigned 16-bit big-endian value as bits
static void append_u16_be_bits(std::vector<uint8_t>& out_bits, uint16_t v)
{
    for (int i = 15; i >= 0; --i) out_bits.push_back((v >> i) & 1u);
}

// CRC-16/CCITT-FALSE: poly=0x1021, init=0xFFFF, refin=false, refout=false, xorout=0x0000
static uint16_t crc16_ccitt_false(const std::vector<uint8_t>& bytes)
{
    uint16_t crc = 0xFFFFu;
    for (uint8_t b : bytes) {
        crc ^= static_cast<uint16_t>(b) << 8;
        for (int i = 0; i < 8; i++) {
            if (crc & 0x8000u) crc = static_cast<uint16_t>((crc << 1) ^ 0x1021u);
            else              crc = static_cast<uint16_t>(crc << 1);
        }
    }
    return crc;
}

static void print_hex_bytes(const std::vector<uint8_t>& v, size_t maxn = 0)
{
    size_t n = (maxn == 0) ? v.size() : std::min(maxn, v.size());
    for (size_t i = 0; i < n; i++) std::printf("%02x ", v[i]);
}

static void print_bits_prefix(const std::vector<uint8_t>& b, size_t n = 64)
{
    size_t k = std::min(n, b.size());
    for (size_t i = 0; i < k; i++) std::cout << int(b[i]);
    if (b.size() > k) std::cout << "...";
}

// ============================
// Inner 256B payload format
// ============================

static constexpr uint8_t INNER_MAGIC0 = 'H';
static constexpr uint8_t INNER_MAGIC1 = '3';
static constexpr uint8_t INNER_VERSION = 1;
static constexpr size_t INNER_HEADER_SIZE = 16;
static constexpr size_t INNER_TOTAL_SIZE = 256;
static constexpr size_t INNER_DATA_MAX = INNER_TOTAL_SIZE - INNER_HEADER_SIZE; // 240 bytes

enum class InnerType : uint8_t {
    TEXT       = 1,
    FILE_META  = 2,
    FILE_CHUNK = 3,
    FILE_END   = 4
};

struct InnerPayload {
    uint8_t version = INNER_VERSION;
    InnerType type = InnerType::TEXT;
    uint16_t file_id = 0;
    uint16_t chunk_idx = 0;
    uint16_t total_chunks = 0;
    uint16_t data_len = 0; // 0..240
    std::array<uint8_t, 4> reserved{{0,0,0,0}};
    std::vector<uint8_t> data;
};

static std::vector<uint8_t> build_inner_payload(const InnerPayload& in)
{
    // Fill with a transition-rich pattern to avoid long runs of zeros
    std::vector<uint8_t> buf(INNER_TOTAL_SIZE, 0xAA);
    buf[0] = INNER_MAGIC0;
    buf[1] = INNER_MAGIC1;
    buf[2] = in.version;
    buf[3] = static_cast<uint8_t>(in.type);
    buf[4] = static_cast<uint8_t>((in.file_id >> 8) & 0xFF);
    buf[5] = static_cast<uint8_t>(in.file_id & 0xFF);
    buf[6] = static_cast<uint8_t>((in.chunk_idx >> 8) & 0xFF);
    buf[7] = static_cast<uint8_t>(in.chunk_idx & 0xFF);
    buf[8] = static_cast<uint8_t>((in.total_chunks >> 8) & 0xFF);
    buf[9] = static_cast<uint8_t>(in.total_chunks & 0xFF);

    uint16_t dl = std::min<uint16_t>(INNER_DATA_MAX, in.data_len);
    buf[10] = static_cast<uint8_t>((dl >> 8) & 0xFF);
    buf[11] = static_cast<uint8_t>(dl & 0xFF);

    buf[12] = in.reserved[0];
    buf[13] = in.reserved[1];
    buf[14] = in.reserved[2];
    buf[15] = in.reserved[3];

    size_t to_copy = std::min<size_t>(dl, in.data.size());
    if (to_copy > 0) {
        std::copy_n(in.data.begin(), to_copy, buf.begin() + INNER_HEADER_SIZE);
    }
    return buf;
}

static bool parse_inner_payload(const std::vector<uint8_t>& buf, InnerPayload& out)
{
    if (buf.size() < INNER_TOTAL_SIZE) return false;
    if (buf[0] != INNER_MAGIC0 || buf[1] != INNER_MAGIC1) return false;
    out.version = buf[2];
    out.type = static_cast<InnerType>(buf[3]);
    out.file_id = static_cast<uint16_t>((buf[4] << 8) | buf[5]);
    out.chunk_idx = static_cast<uint16_t>((buf[6] << 8) | buf[7]);
    out.total_chunks = static_cast<uint16_t>((buf[8] << 8) | buf[9]);
    out.data_len = static_cast<uint16_t>((buf[10] << 8) | buf[11]);
    out.reserved = {buf[12], buf[13], buf[14], buf[15]};

    if (out.data_len > INNER_DATA_MAX) return false;
    out.data.assign(buf.begin() + INNER_HEADER_SIZE,
                    buf.begin() + INNER_HEADER_SIZE + out.data_len);
    return true;
}

// ============================
// Preamble generation
// ============================

static std::vector<uint8_t> preamble_custom_bits()
{
    const std::vector<uint8_t> pre_bytes = {
        0xA5, 0x5A, 0xA5, 0x5A, 0xA5, 0x5A, 0xA5, 0x5A
    };
    return bytes_to_bits_msb_first(pre_bytes);
}

static std::vector<uint8_t> preamble_barker13_repeat(int reps)
{
    static const uint8_t b13[13] = {1,1,1,1,1,0,0,1,1,0,1,0,1};
    std::vector<uint8_t> out;
    out.reserve(13 * (size_t)reps);
    for (int r = 0; r < reps; r++) out.insert(out.end(), b13, b13 + 13);
    return out;
}

static std::vector<uint8_t> preamble_mseq(int order, uint32_t poly_mask, uint32_t seed)
{
    const int L = (1 << order) - 1;
    uint32_t reg = seed & ((1u << order) - 1u);
    if (reg == 0) reg = 1;

    std::vector<uint8_t> out;
    out.reserve((size_t)L);

    for (int i = 0; i < L; i++) {
        uint8_t bit = reg & 1u; // output LSB
        out.push_back(bit);

        uint32_t x = reg & poly_mask;
        uint32_t fb = (__builtin_parity(x) ? 1u : 0u);

        reg >>= 1;
        reg |= (fb << (order - 1));
    }
    return out;
}

static bool parse_hex_bytes(const std::string& hex, std::vector<uint8_t>& out_bytes)
{
    auto hexval = [](char c)->int {
        if (c >= '0' && c <= '9') return c - '0';
        if (c >= 'a' && c <= 'f') return 10 + (c - 'a');
        if (c >= 'A' && c <= 'F') return 10 + (c - 'A');
        return -1;
    };

    if (hex.size() % 2 != 0) return false;

    out_bytes.clear();
    out_bytes.reserve(hex.size() / 2);

    for (size_t i = 0; i < hex.size(); i += 2) {
        int hi = hexval(hex[i]);
        int lo = hexval(hex[i + 1]);
        if (hi < 0 || lo < 0) return false;
        out_bytes.push_back((uint8_t)((hi << 4) | lo));
    }
    return true;
}

// ============================
// Framing (NEW):
//   [preamble_bits][len_bits:16 BE][seq:16 BE][payload_bits][crc16:16 BE]
// CRC16 over: LEN bits (BE u16) || SEQ (BE u16) || payload bytes
// ============================

static std::vector<uint8_t> build_packet_bits_crc16_seq(const std::vector<uint8_t>& preamble_bits,
                                                        const std::vector<uint8_t>& payload_bits,
                                                        uint16_t seq)
{
    uint16_t len_bits = static_cast<uint16_t>(payload_bits.size());

    std::vector<uint8_t> hdr_bytes = {
        static_cast<uint8_t>((len_bits >> 8) & 0xFF),
        static_cast<uint8_t>(len_bits & 0xFF),
        static_cast<uint8_t>((seq >> 8) & 0xFF),
        static_cast<uint8_t>(seq & 0xFF)
    };

    std::vector<uint8_t> payload_bytes = bits_to_bytes_msb_first(payload_bits);

    std::vector<uint8_t> crc_input;
    crc_input.reserve(hdr_bytes.size() + payload_bytes.size());
    crc_input.insert(crc_input.end(), hdr_bytes.begin(), hdr_bytes.end());
    crc_input.insert(crc_input.end(), payload_bytes.begin(), payload_bytes.end());

    uint16_t crc = crc16_ccitt_false(crc_input);

    std::cout << "[TXCRC] seq=" << seq
              << " len_bits=" << len_bits
              << " crc=0x" << std::hex << std::setw(4) << std::setfill('0') << crc
              << std::dec << "\n";
    std::cout << "[TXPAY] first32=";
    print_hex_bytes(payload_bytes, 32);
    std::cout << "\n";

    std::vector<uint8_t> pkt;
    pkt.reserve(preamble_bits.size() + 16 + 16 + payload_bits.size() + 16);

    pkt.insert(pkt.end(), preamble_bits.begin(), preamble_bits.end());
    append_u16_be_bits(pkt, len_bits);
    append_u16_be_bits(pkt, seq);
    pkt.insert(pkt.end(), payload_bits.begin(), payload_bits.end());
    append_u16_be_bits(pkt, crc);

    return pkt;
}

// ============================
// Payload builder (bigger frames)
// ============================

static std::vector<uint8_t> build_payload_bytes(const std::string& base_msg,
                                                size_t target_len_bytes,
                                                bool add_newline)
{
    std::string msg = base_msg;
    if (add_newline && (msg.empty() || msg.back() != '\n')) msg.push_back('\n');

    std::vector<uint8_t> out;
    out.reserve(target_len_bytes);

    if (!msg.empty()) {
        size_t i = 0;
        while (out.size() < target_len_bytes) {
            out.push_back((uint8_t)msg[i]);
            i++;
            if (i == msg.size()) i = 0;
        }
        return out;
    }

    uint8_t pad = 0x41;
    while (out.size() < target_len_bytes) {
        out.push_back(pad);
        pad++;
        if (pad > 0x5A) pad = 0x41;
    }
    return out;
}

// ============================
// Main
// ============================

int main(int argc, char** argv) {
    std::cout << "Starting HackRF BPSK TX test (CRC16+SEQ framing, selectable preamble) ...\n";

    // ----- RF/MOD CONFIG -----
    const int sps = 8;
    const double rolloff = 0.35;
    const int span = 6;
    const uint64_t freq_hz = 100000000ULL; // 100 MHz
    const uint32_t sample_rate = 2000000;  // 2 MS/s
    const uint32_t txvga_gain = 20;
    // -------------------------

    // Defaults
    std::string msg = "hello from hackrf_modem3";
    std::string preamble_mode = "custom";
    size_t lenbytes = 256;
    bool add_newline = true;
    bool use_file = false;
    std::string file_path;

    // New TX control defaults
    int repeat = 0;             // 0 => legacy: run until SIGINT
    int gap_ms = 20;            // when repeat>0, add silence gap each loop
    int duration_s = 0;         // if set >0, run for duration and exit
    uint16_t seq_start = 0;
    int dev_index = -1;         // -1 => old behavior (if 2 devices, use 1 else 0)

    // Parse CLI:
    //   ./tx_test "MSG" --preamble=... --lenbytes=N --nonewline
    //                --repeat=K --gap_ms=MS --duration=S --seq_start=U16 --dev_index=K
    int argi = 1;
    if (argc > 1 && argv[1] && argv[1][0] != '-') {
        msg = argv[1];
        argi = 2;
    }
    for (int i = argi; i < argc; i++) {
        std::string a = argv[i];
        if (a.rfind("--preamble=", 0) == 0) preamble_mode = a.substr(std::string("--preamble=").size());
        else if (a.rfind("--lenbytes=", 0) == 0) lenbytes = (size_t)std::stoul(a.substr(std::string("--lenbytes=").size()));
        else if (a == "--nonewline") add_newline = false;
        else if (a.rfind("--repeat=", 0) == 0) repeat = std::stoi(a.substr(std::string("--repeat=").size()));
        else if (a.rfind("--gap_ms=", 0) == 0) gap_ms = std::stoi(a.substr(std::string("--gap_ms=").size()));
        else if (a.rfind("--duration=", 0) == 0) duration_s = std::stoi(a.substr(std::string("--duration=").size()));
        else if (a.rfind("--seq_start=", 0) == 0) seq_start = (uint16_t)std::stoul(a.substr(std::string("--seq_start=").size()));
        else if (a.rfind("--dev_index=", 0) == 0) dev_index = std::stoi(a.substr(std::string("--dev_index=").size()));
        else if (a.rfind("--file=", 0) == 0) {
            use_file = true;
            file_path = a.substr(std::string("--file=").size());
        }
    }

    std::cout << "[TX] BUILD_MARKER file_mode=" << (use_file ? 1 : 0)
              << " file_path=" << (file_path.empty() ? "<EMPTY>" : file_path)
              << "\n";

    // Build preamble bits
    std::vector<uint8_t> preamble_bits;
    if (preamble_mode == "custom") {
        preamble_bits = preamble_custom_bits();
    } else if (preamble_mode == "barker13") {
        preamble_bits = preamble_barker13_repeat(8);
    } else if (preamble_mode == "pn63") {
        preamble_bits = preamble_mseq(6, /*poly_mask=*/0b000011u, /*seed=*/0x2Fu);
    } else if (preamble_mode == "pn127") {
        preamble_bits = preamble_mseq(7, /*poly_mask=*/0b0001001u, /*seed=*/0x5Fu);
    } else if (preamble_mode.rfind("bytes:", 0) == 0) {
        std::string hex = preamble_mode.substr(6);
        std::vector<uint8_t> pre_bytes;
        if (!parse_hex_bytes(hex, pre_bytes)) {
            std::cerr << "Invalid --preamble=bytes:... hex string\n";
            return EXIT_FAILURE;
        }
        preamble_bits = bytes_to_bits_msb_first(pre_bytes);
    } else {
        std::cerr << "Unknown preamble mode: " << preamble_mode << "\n";
        return EXIT_FAILURE;
    }

    // Build payloads (may be multiple when sending a file)
    std::vector<std::vector<uint8_t>> payloads_bytes;

    if (use_file) {
        std::ifstream fin(file_path, std::ios::binary);
        if (!fin) {
            std::cerr << "Failed to open file: " << file_path << "\n";
            return EXIT_FAILURE;
        }
        std::vector<uint8_t> file_bytes((std::istreambuf_iterator<char>(fin)),
                                        std::istreambuf_iterator<char>());

        const size_t chunk_size = INNER_DATA_MAX; // 240
        uint32_t total_chunks = (file_bytes.size() + chunk_size - 1) / chunk_size;

        // file_id is u16 in header; randomize lower 16 bits
        std::random_device rd;
        uint32_t fid32 = (static_cast<uint32_t>(rd()) << 16) ^ rd();
        uint16_t file_id = static_cast<uint16_t>(fid32 & 0xFFFFu);

        auto basename = [](const std::string& path)->std::string {
            auto pos = path.find_last_of("/\\");
            if (pos == std::string::npos) return path;
            return path.substr(pos + 1);
        };
        std::string fname = basename(file_path);

        // FILE_META (repeat a few times for robustness)
        auto make_meta_bytes = [&](void) {
            InnerPayload meta;
            meta.type = InnerType::FILE_META;
            meta.file_id = file_id;
            meta.chunk_idx = 0;
            meta.total_chunks = static_cast<uint16_t>(std::min<uint32_t>(0xFFFF, total_chunks));

            std::string meta_str = "name:" + fname +
                                   "\nsize:" + std::to_string(file_bytes.size()) +
                                   "\nchunks:" + std::to_string(total_chunks) +
                                   "\nchunk_size:" + std::to_string(chunk_size) + "\n";
            if (meta_str.size() > INNER_DATA_MAX) meta_str.resize(INNER_DATA_MAX);
            meta.data.assign(meta_str.begin(), meta_str.end());
            meta.data_len = static_cast<uint16_t>(meta.data.size());
            return build_inner_payload(meta);
        };

        const int META_REPS = 3;
        for (int i = 0; i < META_REPS; i++) {
            payloads_bytes.push_back(make_meta_bytes());
        }

        std::cout << "[TXDBG] first_frame_first16=";
        print_hex_bytes(payloads_bytes[0], 16);
        std::cout << "\n";

        // FILE_CHUNK frames
        for (uint32_t ci = 0; ci < total_chunks; ci++) {
            size_t start = ci * chunk_size;
            size_t len = std::min(chunk_size, file_bytes.size() - start);
            InnerPayload chunk;
            chunk.type = InnerType::FILE_CHUNK;
            chunk.file_id = file_id;
            chunk.chunk_idx = static_cast<uint16_t>(ci);
            chunk.total_chunks = static_cast<uint16_t>(std::min<uint32_t>(0xFFFF, total_chunks));
            chunk.data_len = static_cast<uint16_t>(len);
            chunk.data.assign(file_bytes.begin() + start, file_bytes.begin() + start + len);
            payloads_bytes.push_back(build_inner_payload(chunk));
        }

        // FILE_END (repeat a few times)
        auto make_end_bytes = [&]() {
            InnerPayload endp;
            endp.type = InnerType::FILE_END;
            endp.file_id = file_id;
            endp.total_chunks = static_cast<uint16_t>(std::min<uint32_t>(0xFFFF, total_chunks));
            std::string end_str = "end size=" + std::to_string(file_bytes.size());
            if (end_str.size() > INNER_DATA_MAX) end_str.resize(INNER_DATA_MAX);
            endp.data.assign(end_str.begin(), end_str.end());
            endp.data_len = static_cast<uint16_t>(endp.data.size());
            return build_inner_payload(endp);
        };

        const int END_REPS = 3;
        for (int i = 0; i < END_REPS; i++) {
            payloads_bytes.push_back(make_end_bytes());
        }

        std::cout << "[TX] FILE mode: " << file_path
                  << " bytes=" << file_bytes.size()
                  << " chunks=" << total_chunks
                  << " file_id=" << file_id
                  << "\n";

        // TEMP DEBUG: only send first frame (META)
        if (!payloads_bytes.empty()) {
            payloads_bytes = { payloads_bytes[0] };
            std::cout << "[TX] DEBUG: forcing only META frame\n";
        }
        std::cout << "[TXDBG] payloads_bytes.size()=" << payloads_bytes.size() << "\n";
        if (!payloads_bytes.empty()) {
            std::cout << "[TXDBG] first_frame_type=0x"
                      << std::hex << int(payloads_bytes[0][3]) << std::dec << "\n";
        }
    } else {
        std::vector<uint8_t> payload_bytes = build_payload_bytes(msg, lenbytes, add_newline);
        payloads_bytes.push_back(std::move(payload_bytes));
    }

    std::cout << "[TX] preamble_mode=" << preamble_mode
              << " preamble_bits=" << preamble_bits.size()
              << " preamble_prefix=";
    print_bits_prefix(preamble_bits, 64);
    std::cout << "\n";

    if (!use_file) {
        auto &payload_bytes = payloads_bytes[0];
        std::cout << "[TX] Payload bytes (" << payload_bytes.size() << "): ";
        print_hex_bytes(payload_bytes, 32);
        if (payload_bytes.size() > 32) std::cout << "...";
        std::cout << "\n";
        std::cout << "[TX] Payload bits: " << payload_bytes.size() * 8 << "\n";
    } else {
        std::cout << "[TX] FILE payloads: " << payloads_bytes.size() << " frames\n";
    }
    std::cout << "[TX] repeat=" << repeat << " gap_ms=" << gap_ms
              << " duration=" << duration_s << " seq_start=" << seq_start << "\n";

    // Modulator (reused)
    BPSKModulator mod(sps, rolloff, span);

    // Build waveform for ONE "loop": packet(seq_start) + optional silence gap
    // We transmit by looping the waveform; repeat/duration controls how long we loop.
    {// Build waveform burst: repeat packets with seq incrementing
    std::vector<std::complex<float>> wf_all;
    std::vector<uint8_t> first_packet_bits;
    wf_all.reserve(tx_waveform.size() * (size_t)std::max(1, repeat)); // rough

    int K = 0;
    if (use_file) {
        // One stream per loop; loop repeats in TX callback
        K = (repeat > 0) ? repeat : 1;
    } else {
        // Legacy text mode: build many seqs in one loop for uniqueness
        K = (repeat > 0) ? repeat : 1024;
    }

    uint32_t seq_counter = seq_start;

    for (int k = 0; k < K; k++) {
        for (auto &pb : payloads_bytes) {
            auto payload_bits = bytes_to_bits_msb_first(pb);
            auto packet_bits = build_packet_bits_crc16_seq(
                preamble_bits, payload_bits, static_cast<uint16_t>(seq_counter++));

            if (first_packet_bits.empty()) {
                first_packet_bits = packet_bits;
                std::cout << "[TXDBG] packet_bits_prefix=";
                print_bits_prefix(first_packet_bits, 128);
                std::cout << "\n";
            }

            auto wf = mod.modulate(packet_bits);
            if (wf.empty()) { std::cerr << "empty wf\n"; return EXIT_FAILURE; }

            // Append gap silence
            if (gap_ms > 0) {
                const size_t gap_samps = (size_t)((sample_rate * (uint64_t)gap_ms) / 1000ULL);
                wf.insert(wf.end(), gap_samps, std::complex<float>(0.0f, 0.0f));
            }

            wf_all.insert(wf_all.end(), wf.begin(), wf.end());
        }
    }

    tx_waveform = std::move(wf_all);

    }

    std::cout << "[TX] Waveform samples (1 loop): " << tx_waveform.size()
              << " (sps=" << sps << ")\n";

    tx_index.store(0);

    // HackRF init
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
    int target_index = 0;
    if (dev_index >= 0) target_index = dev_index;
    else target_index = (list->devicecount > 1) ? 1 : 0;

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

    std::cout << "[TX] Transmitting framed BPSK packets on "
              << (freq_hz / 1e6) << " MHz.\n";

    // Control run length
    uint64_t sent_packets = 0;

    if (repeat > 0) {
        double seconds = (double)tx_waveform.size() / (double)sample_rate;
        auto t0 = std::chrono::steady_clock::now();
        while (!stop_tx) {
            auto now = std::chrono::steady_clock::now();
            if (std::chrono::duration<double>(now - t0).count() >= seconds) break;
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
        }
        sent_packets = (uint64_t)repeat;
        stop_tx = true;
    }

    else if (duration_s > 0) {
        std::cout << "[TX] Duration mode: seconds=" << duration_s << "\n";
        auto t0 = std::chrono::steady_clock::now();
        while (!stop_tx) {
            auto now = std::chrono::steady_clock::now();
            double elapsed = std::chrono::duration<double>(now - t0).count();
            if (elapsed >= (double)duration_s) break;
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
        }
        // In duration mode, we can't know exact packets without explicit loop counting.
        // Still print an estimate.
        double seconds_per_loop = (double)tx_waveform.size() / (double)sample_rate;
        sent_packets = (uint64_t)std::floor((double)duration_s / seconds_per_loop);
        stop_tx = true;
    } else {
        std::cout << "[TX] Legacy mode: Ctrl+C to stop...\n";
        while (!stop_tx) {
            std::this_thread::sleep_for(std::chrono::milliseconds(200));
        }
        sent_packets = 0; // unknown
    }

    hackrf_stop_tx(device);
    hackrf_close(device);
    hackrf_device_list_free(list);
    hackrf_exit();

    std::cout << "[TX] TX stopped. sent_packets=" << sent_packets << "\n";
    std::cout << "sent_packets=" << sent_packets << "\n"; // machine-parseable for scripts
    return EXIT_SUCCESS;
}
