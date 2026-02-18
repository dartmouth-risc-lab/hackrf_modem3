// src/rx_view.cc
#include <iostream>
#include <vector>
#include <complex>
#include <csignal>
#include <atomic>
#include <thread>
#include <chrono>
#include <algorithm>
#include <numeric>
#include <mutex>
#include <fstream>
#include <cstdlib>
#include <string>
#include <iomanip>
#include <cmath>
#include <unordered_set>
#include <unordered_map>
#include <sstream>
#include <cctype>
#include <array>
#include <cstring>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <sys/socket.h>
#include <unistd.h>

#include <libhackrf/hackrf.h>
#include <liquid/liquid.h>

#include "modem/mueller_muller.h"
#include "modem/costas_loop.h"

// Add these near your other static variables
static std::complex<float> prev_in = {0,0};
static std::complex<float> prev_out = {0,0};
const float dc_alpha = 0.995f;

// ============================================================
// CRC16 + bit/byte helpers
// Packet bits:
//   [preamble_bits][len_bits:16 BE][seq:16 BE][payload_bits][crc16:16 BE]
// CRC16 computed over: LEN(u16 BE) || SEQ(u16 BE) || payload bytes
// ============================================================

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
        if (k == 8) {
            out.push_back(cur);
            cur = 0;
            k = 0;
        }
    }
    if (k != 0) {
        cur <<= (8 - k);
        out.push_back(cur);
    }
    return out;
}

static void hexdump_bytes(const std::vector<uint8_t>& b, size_t maxn=16)
{
    size_t n = std::min(maxn, b.size());
    for (size_t i = 0; i < n; i++) {
        std::cout << std::hex << std::setw(2) << std::setfill('0')
                  << (unsigned)b[i] << (i+1<n ? " " : "");
    }
    std::cout << std::dec;
}

// ============================================================
// Preamble variants (match TX)
// ============================================================

static std::vector<uint8_t> bytes_to_bits_msb_first(const std::vector<uint8_t>& bytes)
{
    std::vector<uint8_t> bits;
    bits.reserve(bytes.size() * 8);
    for (uint8_t b : bytes) {
        for (int i = 7; i >= 0; i--) bits.push_back((b >> i) & 1u);
    }
    return bits;
}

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

static void print_bits_prefix(const std::vector<uint8_t>& b, size_t n = 64)
{
    size_t k = std::min(n, b.size());
    for (size_t i = 0; i < k; i++) std::cout << int(b[i]);
    if (b.size() > k) std::cout << "...";
}

// ============================================================
// Inner 256B payload format (shared with TX)
// ============================================================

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
    // Fill with a transition-rich pattern to avoid long zero runs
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

// ============================================================
// Frame decode (header with SEQ)
// ============================================================

struct FrameResult {
    bool have_full = false;
    bool len_sane = false;
    bool byte_aligned = false;

    uint16_t payload_len_bits = 0;
    uint16_t seq = 0;

    uint16_t rx_crc16 = 0;
    uint16_t calc_crc16 = 0;
    bool crc_ok = false;

    int crc_shift_bits = 0;
    uint16_t rx_crc16_expected = 0;
    uint16_t rx_crc16_m16 = 0;
    uint16_t rx_crc16_p16 = 0;

    std::vector<uint8_t> payload_bytes;
    std::string ascii;
};

// STEP A: enforce exact payload length (for now)
static FrameResult try_decode_frame_crc16_seq_fixedlen(const std::vector<uint8_t>& bits,
                                                       size_t preamble_start,
                                                       size_t preamble_len_bits,
                                                       bool msb_first_bytes,
                                                       uint16_t expect_len_bits)
{
    FrameResult R;

    const size_t len_off = preamble_start + preamble_len_bits;

    uint16_t payload_len_bits = 0;
    if (!bits_to_u16_be(bits, len_off, payload_len_bits)) return R;

    uint16_t seq = 0;
    if (!bits_to_u16_be(bits, len_off + 16, seq)) return R;

    R.payload_len_bits = payload_len_bits;
    R.seq = seq;
    R.byte_aligned = ((payload_len_bits % 8) == 0);

    // Hard-require exact length (256B => 2048 bits)
    R.len_sane = R.byte_aligned && (payload_len_bits == expect_len_bits);
    if (!R.len_sane) return R;

    const size_t payload_off = len_off + 32; // LEN(16) + SEQ(16)
    const size_t crc_expected_off = payload_off + payload_len_bits;

    if (crc_expected_off + 16 > bits.size()) return R;
    R.have_full = true;

    std::vector<uint8_t> payload_bytes =
        msb_first_bytes
            ? pack_bits_to_bytes_msb_first(bits, payload_off, payload_len_bits)
            : std::vector<uint8_t>(); // (we won't use LSB path in Step A)

    R.payload_bytes = payload_bytes;

    // CRC input: LEN(u16 BE) || SEQ(u16 BE) || payload bytes
    std::vector<uint8_t> crc_input;
    crc_input.reserve(4 + payload_bytes.size());
    crc_input.push_back(static_cast<uint8_t>((payload_len_bits >> 8) & 0xFF));
    crc_input.push_back(static_cast<uint8_t>(payload_len_bits & 0xFF));
    crc_input.push_back(static_cast<uint8_t>((seq >> 8) & 0xFF));
    crc_input.push_back(static_cast<uint8_t>(seq & 0xFF));
    crc_input.insert(crc_input.end(), payload_bytes.begin(), payload_bytes.end());

    uint16_t calc = crc16_ccitt_false(crc_input);
    R.calc_crc16 = calc;

    // NOTE: Step A: do NOT do +/-16 CRC “shifts” anymore; it creates false positives.
    // If alignment is off by 16 bits, that’s a sync bug we should fix upstream.
    uint16_t rx0 = 0;
    bool ok0 = bits_to_u16_be(bits, crc_expected_off, rx0);
    if (ok0) R.rx_crc16_expected = rx0;

    if (ok0 && rx0 == calc) {
        R.crc_ok = true;
        R.rx_crc16 = rx0;
        R.crc_shift_bits = 0;
        R.ascii.assign(payload_bytes.begin(), payload_bytes.end());
    } else {
        R.crc_ok = false;
        R.rx_crc16 = ok0 ? rx0 : 0;
        R.crc_shift_bits = 0;
    }

    return R;
}

// ============================================================
// RX plumbing
// ============================================================

static volatile bool stop_rx = false;
static hackrf_device* g_device = nullptr;

static std::vector<std::complex<float>> rx_buffer;
static std::mutex rx_mutex;

static bool use_mm = false;
static bool use_liquid = false;
static bool print_ascii = false;
static bool verbose_frame_tries = false; // gates [FrameTry] spam

static std::vector<std::complex<float>> last_syms;
static std::vector<uint8_t> last_bits;

static float pwr_enter = 0.0012f;   // EMA must rise above this to "open" gate
static float pwr_exit  = 0.0009f;   // EMA must fall below this to "close" gate (lower than enter)
static int   pwr_hang_ms = 250;     // keep gate open this long after it first opens

// Optional: keep backward compat with --pwr_thresh
static float pwr_thresh = 0.0012f;

// ===================== LIVE IQ PLOT STREAM (UDP) =====================

static bool enable_iq_stream = false;
static std::string iq_host = "127.0.0.1";
static int iq_port = 7355;

// ring buffer of most recent symbols (post-Costas is usually what you want to visualize)
static std::vector<std::complex<float>> iq_ring;
static size_t iq_ring_w = 0;
static std::mutex iq_ring_mutex;

static std::atomic<bool> iq_thread_stop{false};
static std::thread iq_thread;

// Configure how many points you want on-screen and FPS
static size_t iq_points_per_frame = 2048;  // constellation density
static int iq_fps = 20;

// Simple packet header (little-endian host order; viewer assumes same)
struct IQPktHdr {
    uint32_t magic;      // 'I''Q''P''1'
    uint32_t seq;        // increments each packet
    uint32_t n;          // number of complex samples
    uint32_t flags;      // 0 for now
};

static void iq_ring_init(size_t capacity)
{
    std::lock_guard<std::mutex> lk(iq_ring_mutex);
    iq_ring.assign(capacity, {0.0f, 0.0f});
    iq_ring_w = 0;
}

static void iq_ring_push(const std::vector<std::complex<float>>& syms)
{
    if (!enable_iq_stream) return;
    std::lock_guard<std::mutex> lk(iq_ring_mutex);
    if (iq_ring.empty()) return;

    for (const auto& s : syms) {
        iq_ring[iq_ring_w] = s;
        iq_ring_w = (iq_ring_w + 1) % iq_ring.size();
    }
}

// Copy last K points in time order into out[]
static void iq_ring_get_last(size_t K, std::vector<std::complex<float>>& out)
{
    out.clear();
    std::lock_guard<std::mutex> lk(iq_ring_mutex);
    if (iq_ring.empty()) return;

    K = std::min(K, iq_ring.size());
    out.resize(K);

    // iq_ring_w points to next write position; last sample is at (iq_ring_w-1)
    size_t end = iq_ring_w;
    size_t start = (end + iq_ring.size() - K) % iq_ring.size();

    if (start < end) {
        std::copy(iq_ring.begin() + start, iq_ring.begin() + end, out.begin());
    } else {
        size_t first = iq_ring.size() - start;
        std::copy(iq_ring.begin() + start, iq_ring.end(), out.begin());
        std::copy(iq_ring.begin(), iq_ring.begin() + end, out.begin() + first);
    }
}

static void iq_sender_thread()
{
    int sock = ::socket(AF_INET, SOCK_DGRAM, 0);
    if (sock < 0) {
        std::perror("[IQ] socket");
        return;
    }

    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port = htons((uint16_t)iq_port);
    if (::inet_pton(AF_INET, iq_host.c_str(), &addr.sin_addr) != 1) {
        std::cerr << "[IQ] inet_pton failed for " << iq_host << "\n";
        ::close(sock);
        return;
    }

    uint32_t seq = 0;
    std::vector<std::complex<float>> window;
    std::vector<float> payload; // interleaved I,Q float32

    const int sleep_ms = (iq_fps > 0) ? (1000 / iq_fps) : 50;

    while (!iq_thread_stop.load()) {
        iq_ring_get_last(iq_points_per_frame, window);

        // Build packet: header + 2*N floats
        IQPktHdr hdr;
        hdr.magic = 0x31505149u; // 'I''Q''P''1' in little-endian
        hdr.seq = seq++;
        hdr.n = (uint32_t)window.size();
        hdr.flags = 0;

        payload.resize(window.size() * 2);
        for (size_t i = 0; i < window.size(); i++) {
            payload[2*i + 0] = window[i].real();
            payload[2*i + 1] = window[i].imag();
        }

        // send as one datagram
        std::vector<uint8_t> pkt(sizeof(IQPktHdr) + payload.size() * sizeof(float));
        std::memcpy(pkt.data(), &hdr, sizeof(hdr));
        std::memcpy(pkt.data() + sizeof(hdr), payload.data(), payload.size() * sizeof(float));

        (void)::sendto(sock, pkt.data(), pkt.size(), 0,
                      (sockaddr*)&addr, sizeof(addr));

        std::this_thread::sleep_for(std::chrono::milliseconds(sleep_ms));
    }

    ::close(sock);
}

static void sigint_handler(int)
{
    std::cerr << "[!] SIGINT received, stopping RX..." << std::endl;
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

// ============================================================
// Bit extraction (Step A: single mode)
// ============================================================

static std::vector<uint8_t> hard_slice_bits(const std::vector<std::complex<float>>& syms)
{
    std::vector<uint8_t> bits;
    bits.reserve(syms.size());
    for (auto &s : syms) {
        // NOTE: BPSK mapping depends on your TX; we'll resolve polarity using preamble corr sign.
        uint8_t b = (s.real() < 0) ? 1 : 0;
        bits.push_back(b);
    }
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

static void invert_bits_inplace(std::vector<uint8_t>& bits)
{
    for (auto &b : bits) b ^= 1u;
}

// Signed correlation in [-1,1] (using +/-1 mapping)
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

struct Hit { size_t idx; float corr_signed; float corr_abs; };

// Find top hits by abs(corr), with separation
static std::vector<Hit> find_preamble_hits_abs(const std::vector<uint8_t>& preamble,
                                               const std::vector<uint8_t>& bits,
                                               float thresh_abs,
                                               size_t max_hits)
{
    std::vector<Hit> hits;
    hits.reserve(512);

    for (size_t i = 0; i + preamble.size() < bits.size(); i++) {
        float c = correlate_bits_signed(preamble, bits, i);
        float a = std::fabs(c);
        if (a >= thresh_abs) hits.push_back({i, c, a});
    }

    std::sort(hits.begin(), hits.end(),
              [](const Hit& A, const Hit& B){ return A.corr_abs > B.corr_abs; });

    std::vector<Hit> out;
    const size_t MIN_SEP = preamble.size() / 2;
    out.reserve(max_hits);

    for (auto &h : hits) {
        bool too_close = false;
        for (auto &k : out) {
            size_t d = (h.idx > k.idx) ? (h.idx - k.idx) : (k.idx - h.idx);
            if (d < MIN_SEP) { too_close = true; break; }
        }
        if (!too_close) out.push_back(h);
        if (out.size() >= max_hits) break;
    }
    return out;
}

static void save_for_visualization(const std::vector<uint8_t>& bits,
                                   const std::vector<std::complex<float>>& syms)
{
    if (bits.empty() || syms.empty()) return;

    std::ofstream fbits("rx_bits.txt");
    for (auto b : bits) fbits << int(b) << "\n";

    std::ofstream fsyms("rx_syms.txt");
    for (auto& s : syms) fsyms << s.real() << " " << s.imag() << "\n";

    std::cout << "[View] Saved rx_bits.txt (" << bits.size()
              << " bits) and rx_syms.txt (" << syms.size() << " symbols).\n";
}

// ============================================================
// Metrics / scoring state
// ============================================================

struct Score {
    uint64_t preamble_hits = 0;
    uint64_t frame_tries = 0;
    uint64_t crc_pass = 0;
    uint64_t crc_fail = 0;

    uint64_t pkt_ok_unique = 0;
    uint64_t pkt_ok_dupe = 0;
    uint64_t pkt_bad = 0;
    uint64_t pkt_emitted = 0;

    uint16_t last_seq = 0;
    bool have_last_seq = false;

    uint64_t next_search_allowed_bit = 0;   // <-- ADD THIS

    std::unordered_set<uint16_t> seen_seq;
};

struct FileRxState {
    uint16_t file_id = 0;
    std::string name;
    size_t total_bytes = 0;
    uint32_t total_chunks = 0;
    size_t chunk_size = INNER_DATA_MAX;
    std::vector<uint8_t> data;
    std::vector<bool> got_chunk;
    uint32_t chunks_received = 0;
    bool done = false;
};

static std::unordered_map<uint16_t, FileRxState> g_files;

static bool ends_with_ci(const std::string& s, const std::string& suffix)
{
    if (s.size() < suffix.size()) return false;
    for (size_t i = 0; i < suffix.size(); i++) {
        char a = std::tolower(static_cast<unsigned char>(s[s.size() - suffix.size() + i]));
        char b = std::tolower(static_cast<unsigned char>(suffix[i]));
        if (a != b) return false;
    }
    return true;
}

static bool parse_meta_fields(const InnerPayload& inner, std::string& name,
                              size_t& total_bytes, size_t& chunk_size, uint32_t& total_chunks)
{
    std::string meta_str(inner.data.begin(), inner.data.begin() + inner.data_len);
    std::stringstream ss(meta_str);
    std::string line;
    total_bytes = 0;
    chunk_size = INNER_DATA_MAX;
    total_chunks = inner.total_chunks;
    while (std::getline(ss, line)) {
        if (line.rfind("name:", 0) == 0) name = line.substr(5);
        else if (line.rfind("size:", 0) == 0) total_bytes = std::stoull(line.substr(5));
        else if (line.rfind("chunk_size:", 0) == 0) chunk_size = std::stoull(line.substr(11));
        else if (line.rfind("chunks:", 0) == 0) total_chunks = static_cast<uint32_t>(std::stoul(line.substr(7)));
    }
    return (total_bytes > 0 && total_chunks > 0);
}

static void maybe_write_file(FileRxState& st)
{
    if (st.done) return;
    if (st.total_chunks == 0) return;
    if (st.chunks_received < st.total_chunks) return;

    std::string fname = "received_" + std::to_string(st.file_id) + ".bin";
    if (!st.name.empty() &&
        (ends_with_ci(st.name, ".png") || ends_with_ci(st.name, ".jpg") || ends_with_ci(st.name, ".jpeg"))) {
        fname = st.name;
    }

    std::ofstream fout(fname, std::ios::binary);
    if (!fout) {
        std::cerr << "[FILE] Failed to open for write: " << fname << "\n";
        return;
    }
    size_t write_len = std::min(st.total_bytes, st.data.size());
    fout.write(reinterpret_cast<const char*>(st.data.data()), static_cast<std::streamsize>(write_len));
    fout.close();
    st.done = true;
    std::cout << "[FILE] saved file_id=" << st.file_id
              << " path=" << fname
              << " bytes=" << write_len
              << " chunks=" << st.total_chunks << "\n";
}


static void print_score_line(const std::string& mode_name, const Score& S)
{
    std::cout
        << "score"
        << " mode=" << mode_name
        << " preamble_hits=" << S.preamble_hits
        << " frame_tries=" << S.frame_tries
        << " crc_pass=" << S.crc_pass
        << " crc_fail=" << S.crc_fail
        << " unique_ok=" << S.pkt_ok_unique
        << " dupe_ok=" << S.pkt_ok_dupe
        << " bad=" << S.pkt_bad
        << " pkt_emitted=" << S.pkt_emitted;

    if (S.have_last_seq) std::cout << " last_seq=" << S.last_seq;
    std::cout << "\n";
}

// ============================================================
// Step A decode: one mode + polarity from preamble sign + refractory
// ============================================================

static bool diagnostic_try_stepA(const std::vector<uint8_t>& preamble,
                                 const std::vector<std::complex<float>>& syms,
                                 bool print_ascii_flag,
                                 Score& score,
                                 uint16_t expect_len_bits)
{
    // Tunables (Step A)
    const float  CORR_THRESH_ABS  = 0.75f;
    const size_t MAX_HITS         = 25;        // was 250
    const uint64_t MAX_PKT_PRINT  = 400;       // throttle
    const int DELTA_RANGE         = 4;         // try small +/- bit shifts
    const size_t SEARCH_WIN       = 4096;      // bits around best_idx to consider for hits

    // Refractory: after a PASS, don’t accept new starts until after the full frame.
    const size_t FRAME_BITS = preamble.size() + 32 + (size_t)expect_len_bits + 16;

    // 1) Hard slice once and differential decode once for correlation
    std::vector<uint8_t> hard = hard_slice_bits(syms);
    std::vector<uint8_t> dd_bits = differential_decode(hard);

    // Refractory should be per-call (per chunk), NOT static across chunks.
    size_t next_allowed_local = 0;

    // 2) Determine polarity from best signed correlation (use abs threshold) on dd_bits
    float best_signed = 0.0f;
    float best_abs = 0.0f;
    size_t best_idx = 0;

    for (size_t i = 0; i + preamble.size() < dd_bits.size(); i++) {
        float c = correlate_bits_signed(preamble, dd_bits, i);
        float a = std::fabs(c);
        if (a > best_abs) { best_abs = a; best_signed = c; best_idx = i; }
    }

    std::cout << "[Diag] mode=hard"
              << " best_abs=" << best_abs
              << " best_signed=" << best_signed
              << " best_idx=" << best_idx
              << " bits=" << hard.size() << "\n";

    if (best_abs < CORR_THRESH_ABS) {
        return false;
    }

    std::cout << "[Diag] polarity: per-hit (no global flip)\n";

    // 3) Find candidate preamble starts (windowed around best_idx)
    std::vector<Hit> hits;
    hits.reserve(MAX_HITS);

    size_t lo = (best_idx > SEARCH_WIN) ? (best_idx - SEARCH_WIN) : 0;
    size_t hi = std::min(dd_bits.size(), best_idx + SEARCH_WIN);

    for (size_t i = lo; i + preamble.size() < hi; i++) {
        float c = correlate_bits_signed(preamble, dd_bits, i);
        float a = std::fabs(c);
        if (a >= CORR_THRESH_ABS) hits.push_back({i, c, a});
    }

    std::sort(hits.begin(), hits.end(),
              [](const Hit& A, const Hit& B){ return A.corr_abs > B.corr_abs; });

    // enforce min separation + truncate
    std::vector<Hit> out;
    const size_t MIN_SEP = preamble.size() / 2;
    for (auto &h : hits) {
        bool too_close = false;
        for (auto &k : out) {
            size_t d = (h.idx > k.idx) ? (h.idx - k.idx) : (k.idx - h.idx);
            if (d < MIN_SEP) { too_close = true; break; }
        }
        if (!too_close) out.push_back(h);
        if (out.size() >= MAX_HITS) break;
    }
    hits.swap(out);

    if (hits.empty()) return false;
    score.preamble_hits += hits.size();

    bool any_success = false;

    // 4) Try to decode around each hit with small delta shifts
    for (size_t h = 0; h < hits.size(); h++) {
        size_t base = hits[h].idx;
        bool inverted = (hits[h].corr_signed < 0.0f);

        if (base < next_allowed_local)   
            continue;

        bool decoded_this_hit = false;

        for (int d = -128; d <= 128; d++) {
            if (decoded_this_hit) break;

            long start = (long)base + d; // shift both ways
            size_t preamble_start = 0;   // keep preamble at frame_bits[0]
            if (start < 0) continue;

            // Require full frame to fit in current buffer
            size_t needed = (size_t)start + FRAME_BITS;
            if (needed > hard.size()) continue;

            score.frame_tries++;

            // Copy frame-sized window from hard bits so we can invert locally if needed
            size_t frame_end = (size_t)start + FRAME_BITS;
            if (frame_end <= (size_t)start) continue;

            std::vector<uint8_t> hard_frame(hard.begin() + start, hard.begin() + frame_end);
            if (inverted) invert_bits_inplace(hard_frame);

            // Differential decode after polarity correction
            std::vector<uint8_t> frame_bits = differential_decode(hard_frame);

            // Verify preamble still aligns at offset 0 after shift
            float c0 = correlate_bits_signed(preamble, frame_bits, 0);
            if (std::fabs(c0) < 0.80f) continue;

            if (score.frame_tries <= 10) {
                std::cout << "[DBG] start=" << start << " d=" << d
                          << " inverted=" << (inverted ? 1 : 0)
                          << " hard_prefix=";
                print_bits_prefix(hard_frame, 64);
                std::cout << " dd_prefix=";
                print_bits_prefix(frame_bits, 64);
                std::cout << " preamble_snip=";
                if (preamble_start < frame_bits.size()) {
                    size_t ps = preamble_start;
                    size_t pe = std::min(ps + (size_t)64, frame_bits.size());
                    for (size_t i = ps; i < pe; i++) std::cout << int(frame_bits[i]);
                    if (pe < frame_bits.size()) std::cout << "...";
                }
                std::cout << "\n";
            }

            if (score.frame_tries <= 20 || verbose_frame_tries) {
                size_t hdr_off = preamble_start + preamble.size();
                std::cout << "[HDR] len_bits=";
                for (size_t i = hdr_off;
                     i < hdr_off + 16 && i < frame_bits.size();
                     ++i) std::cout << int(frame_bits[i]);
                std::cout << " seq_bits=";
                for (size_t i = hdr_off + 16;
                     i < hdr_off + 32 && i < frame_bits.size();
                     ++i) std::cout << int(frame_bits[i]);
                std::cout << "\n";

                size_t crc_off = hdr_off + 32 + expect_len_bits;
                std::cout << "[CRCFLD] bits=";
                for (size_t i = crc_off;
                     i < crc_off + 16 && i < frame_bits.size();
                     ++i) std::cout << int(frame_bits[i]);
                std::cout << " payload0_16=";
                for (size_t i = hdr_off + 32;
                     i < hdr_off + 32 + 16 && i < frame_bits.size();
                     ++i) std::cout << int(frame_bits[i]);
                std::cout << "\n";

                size_t pay_off = hdr_off + 32;
                std::cout << "[PAYHEX] first32=";
                const size_t pay_bytes = 32;
                for (size_t b = 0; b < pay_bytes; ++b) {
                    size_t bit_idx = pay_off + b * 8;
                    if (bit_idx + 8 > frame_bits.size()) break;
                    uint8_t v = 0;
                    for (int k = 0; k < 8; ++k) {
                        v = static_cast<uint8_t>((v << 1) | (frame_bits[bit_idx + k] & 1u));
                    }
                    std::cout << std::hex << std::setw(2) << std::setfill('0')
                              << static_cast<int>(v) << " ";
                }
                std::cout << std::dec << "\n";
            }

            // Step A: MSB-only (TX uses MSB-first per byte)
            FrameResult R = try_decode_frame_crc16_seq_fixedlen(
                frame_bits, preamble_start, preamble.size(),
                /*msb_first_bytes=*/true,
                /*expect_len_bits=*/expect_len_bits
            );

            if (score.frame_tries <= 5) {
                std::cout << "[HDR] len_bits=";
                for (size_t i = preamble_start;
                     i < preamble_start + 16 && i < frame_bits.size();
                     ++i) std::cout << int(frame_bits[i]);
                std::cout << " seq_bits=";
                for (size_t i = preamble_start + 16;
                     i < preamble_start + 32 && i < frame_bits.size();
                     ++i) std::cout << int(frame_bits[i]);
                std::cout << "\n";
            }

            if (!R.len_sane) continue;
            if (!R.have_full) continue;

            if (verbose_frame_tries) {
                std::cout << "  [FrameTry] hit=" << h
                          << " delta=" << d
                          << " len_bits=" << R.payload_len_bits
                          << " seq=" << R.seq
                          << " rx_crc16=0x" << std::hex << std::setw(4) << std::setfill('0') << R.rx_crc16
                          << " calc_crc16=0x" << std::setw(4) << R.calc_crc16
                          << std::dec
                          << " => " << (R.crc_ok ? "PASS" : "FAIL")
                          << "\n";
            }

            if (R.crc_ok) {
                score.crc_pass++;

                bool is_new = score.seen_seq.insert(R.seq).second;
                if (is_new) score.pkt_ok_unique++;
                else        score.pkt_ok_dupe++;

                score.last_seq = R.seq;
                score.have_last_seq = true;

                if (is_new) {
                    last_syms = syms;
                    last_bits = hard;
                    save_for_visualization(last_bits, last_syms);
                }

                if (score.pkt_emitted < MAX_PKT_PRINT) {
                    std::cout << "[PKT] ok=1"
                              << " mode=hard"
                              << (inverted ? "_inv" : "")
                              << " hit=" << h
                              << " delta=" << d
                              << " len_bits=" << R.payload_len_bits
                              << " seq=" << R.seq
                              << (is_new ? " new=1" : " new=0")
                              << "\n";
                    score.pkt_emitted++;
                }

                std::cout << "[PAYLOAD] first16=";
                hexdump_bytes(R.payload_bytes, 16);
                std::cout << "\n";

                bool magic_ok = (R.payload_bytes.size() >= 2 &&
                                 R.payload_bytes[0] == 'H' &&
                                 R.payload_bytes[1] == '3');
                std::cout << "[INNER] magic_ok=" << magic_ok << "\n";

                // Process inner payloads (text or file). Only act on new packets.
                InnerPayload inner;
                if (parse_inner_payload(R.payload_bytes, inner)) {
                    std::cout << "[INNER] type=" << (int)inner.type
                              << " file_id=" << inner.file_id
                              << " chunk_idx=" << inner.chunk_idx
                              << " total_chunks=" << inner.total_chunks
                              << " data_len=" << inner.data_len
                              << "\n";
                    switch (inner.type) {
                        case InnerType::TEXT: {
                            if (print_ascii_flag && inner.data_len <= inner.data.size()) {
                                const size_t MAX_SNIPPET = 120;
                                std::string snippet;
                                snippet.reserve(std::min(inner.data_len, (uint16_t)MAX_SNIPPET));
                                for (size_t i = 0; i < inner.data_len && i < MAX_SNIPPET; i++) {
                                    char c = static_cast<char>(inner.data[i]);
                                    if (c >= 32 && c <= 126) snippet.push_back(c);
                                    else snippet.push_back('.');
                                }
                                std::cout << "[ASCII] len=" << inner.data_len << " text=\"" << snippet << "\"\n";
                            }
                            break;
                        }
                        case InnerType::FILE_META: {
                            size_t total_bytes = 0;
                            size_t chunk_sz = INNER_DATA_MAX;
                            uint32_t total_chunks = inner.total_chunks;
                            std::string name;
                            if (parse_meta_fields(inner, name, total_bytes, chunk_sz, total_chunks)) {
                                FileRxState st;
                                st.file_id = inner.file_id;
                                st.name = name;
                                st.total_bytes = total_bytes;
                                st.total_chunks = total_chunks;
                                st.chunk_size = chunk_sz;
                                st.data.assign(st.total_bytes, 0);
                                st.got_chunk.assign(st.total_chunks, false);
                                st.chunks_received = 0;
                                st.done = false;
                                g_files[inner.file_id] = std::move(st);
                                std::cout << "[FILE] META file_id=" << inner.file_id
                                          << " name=" << name
                                          << " bytes=" << total_bytes
                                          << " chunks=" << total_chunks
                                          << " chunk_size=" << chunk_sz << "\n";
                            }
                            break;
                        }
                        case InnerType::FILE_CHUNK: {
                            auto it = g_files.find(inner.file_id);
                            if (it == g_files.end()) {
                                FileRxState st;
                                st.file_id = inner.file_id;
                                st.total_chunks = inner.total_chunks ? inner.total_chunks : 0; // 0 if unknown
                                st.chunk_size = INNER_DATA_MAX;
                                if (st.total_chunks > 0) {
                                    st.data.assign((size_t)st.total_chunks * st.chunk_size, 0);
                                    st.got_chunk.assign(st.total_chunks, false);
                                }
                                g_files[inner.file_id] = std::move(st);
                                it = g_files.find(inner.file_id);
                                std::cout << "[FILE] created placeholder file_id=" << inner.file_id
                                          << " total_chunks=" << it->second.total_chunks << "\n";
                            }
                            FileRxState& st = it->second;
                            if (inner.chunk_idx >= st.total_chunks) break;
                            if (st.got_chunk[inner.chunk_idx]) break;
                            size_t offset = static_cast<size_t>(inner.chunk_idx) * st.chunk_size;
                            size_t len = std::min<size_t>(inner.data_len, st.chunk_size);
                            if (offset + len > st.data.size()) {
                                // If total_bytes was underestimated, resize up to fit
                                st.data.resize(offset + len, 0);
                            }
                            std::copy_n(inner.data.begin(), len, st.data.begin() + offset);
                            st.got_chunk[inner.chunk_idx] = true;
                            st.chunks_received++;
                            std::cout << "[FILE] CHUNK file_id=" << inner.file_id
                                      << " idx=" << inner.chunk_idx
                                      << " len=" << len
                                      << " recv=" << st.chunks_received << "/"
                                      << st.total_chunks << "\n";
                            maybe_write_file(st);
                            break;
                        }
                        case InnerType::FILE_END: {
                            auto it = g_files.find(inner.file_id);
                            if (it != g_files.end()) {
                                std::cout << "[FILE] END file_id=" << inner.file_id << "\n";
                                maybe_write_file(it->second);
                            }
                            break;
                        }
                        default:
                            break;
                    }
                }

                any_success = true;
                decoded_this_hit = true;

                // Refractory: skip ahead past the full frame
                next_allowed_local = (size_t)start + FRAME_BITS;
            } else {
                score.crc_fail++;
                score.pkt_bad++;

                if (R.have_full && R.len_sane &&
                    (score.frame_tries <= 5 || verbose_frame_tries)) {
                    std::cout << "[CRCDBG] rx_crc16=0x"
                              << std::hex << std::setw(4) << std::setfill('0') << R.rx_crc16_expected
                              << " calc_crc16=0x" << std::setw(4) << R.calc_crc16
                              << std::dec;
                    if (!R.payload_bytes.empty()) {
                        size_t tail_start = (R.payload_bytes.size() > 16)
                                                ? (R.payload_bytes.size() - 16)
                                                : 0;
                        std::vector<uint8_t> tail(R.payload_bytes.begin() + tail_start,
                                                  R.payload_bytes.end());
                        std::cout << " tail16=";
                        hexdump_bytes(tail, tail.size());
                    }
                    std::cout << "\n";
                }

                if (score.pkt_emitted < MAX_PKT_PRINT) {
                    std::cout << "[PKT] ok=0"
                              << " mode=hard"
                              << (inverted ? "_inv" : "")
                              << " hit=" << h
                              << " delta=" << d
                              << " len_bits=" << R.payload_len_bits
                              << " seq=" << R.seq
                              << "\n";
                    score.pkt_emitted++;
                }
            }
        }
    }

    return any_success;
}


// ============================================================
// main
// ============================================================

int main(int argc, char** argv)
{
    // Step A defaults: we’ll stick to pn63 + 256 bytes unless you override preamble
    std::string preamble_mode = "pn63";
    int lna_gain = 20;  // Default LNA
    int vga_gain = 30;  // Default VGA (INCREASED from 20)


    for (int i = 1; i < argc; i++) {
        std::string a = argv[i];
        if (a == "--help" || a == "-h") { // IMPLEMENT HELP
            std::cout << "Usage: ./rx_view [options]\n"
                      << "  --iq             Enable IQ streaming to visualization\n"
                      << "  --lna=N          Set LNA gain (0-40, default 32)\n"
                      << "  --vga=N          Set VGA gain (0-62, default 40)\n"
                      << "  --mm             Use Mueller & Muller recovery\n"
                      << "  --preamble=NAME  Set preamble (pn63, barker13, etc)\n";
            return 0;
        }

        else if (a == "--mm") use_mm = true;
        else if (a == "--liquid") use_liquid = true;
        else if (a == "--print") print_ascii = true;
        else if (a.rfind("--lna=", 0) == 0) lna_gain = std::stoi(a.substr(6)); // ADD THIS
        else if (a.rfind("--vga=", 0) == 0) vga_gain = std::stoi(a.substr(6)); // ADD THIS
        else if (a == "--verbose-tries") verbose_frame_tries = true;
        else if (a.rfind("--pwr_enter=", 0) == 0) {
            pwr_enter = std::stof(a.substr(std::string("--pwr_enter=").size()));
        }
        else if (a.rfind("--pwr_exit=", 0) == 0) {
            pwr_exit = std::stof(a.substr(std::string("--pwr_exit=").size()));
        }
        else if (a.rfind("--pwr_hang_ms=", 0) == 0) {
            pwr_hang_ms = std::stoi(a.substr(std::string("--pwr_hang_ms=").size()));
        }
        else if (a.rfind("--pwr_thresh=", 0) == 0) {
            pwr_thresh = std::stof(a.substr(std::string("--pwr_thresh=").size()));
            pwr_enter = pwr_thresh;
            pwr_exit  = 0.75f * pwr_thresh;   // hysteresis default if user uses old flag
        }
        else if (a == "--iq") enable_iq_stream = true;
        else if (a.rfind("--iq_host=", 0) == 0) iq_host = a.substr(std::string("--iq_host=").size());
        else if (a.rfind("--iq_port=", 0) == 0) iq_port = std::stoi(a.substr(std::string("--iq_port=").size()));
        else if (a.rfind("--iq_points=", 0) == 0) iq_points_per_frame = (size_t)std::stoul(a.substr(std::string("--iq_points=").size()));
        else if (a.rfind("--iq_fps=", 0) == 0) iq_fps = std::stoi(a.substr(std::string("--iq_fps=").size()));
        else if (a.rfind("--preamble=", 0) == 0) preamble_mode = a.substr(std::string("--preamble=").size());
    }

    if (use_liquid) std::cout << "[View] Using liquid-dsp symsync (matched filter + timing recovery).\n";
    else if (use_mm) std::cout << "[View] Using Mueller & Muller timing recovery.\n";
    else std::cout << "[View] Using simple decimate-by-sps (no timing recovery).\n";

    if (print_ascii) std::cout << "[View] Will print ASCII on CRC PASS.\n";
    if (verbose_frame_tries) std::cout << "[View] Verbose FrameTry logging enabled.\n";

    const uint64_t freq_hz = 100000000ULL;
    const uint32_t sample_rate = 2000000;
    const unsigned int sps = 8;

    const float rolloff = 0.35f;
    const unsigned int span_symbols = 6;
    const unsigned int m = span_symbols;
    const unsigned int M = 32;

    // Step A fixed payload length: 256 bytes
    const uint16_t EXPECT_LEN_BITS = 256u * 8u;

    symsync_crcf symsync = nullptr;
    std::vector<float> rrc_taps;

    if (use_liquid) {
        const unsigned int h_len = 2*m*sps + 1;
        rrc_taps.resize(h_len);
        liquid_firdes_rrcos(sps, m, rolloff, 0.0f, rrc_taps.data());
        symsync = symsync_crcf_create(sps, M, rrc_taps.data(), h_len);
        symsync_crcf_set_lf_bw(symsync, 0.01f);
        symsync_crcf_reset(symsync);
    }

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

    if (hackrf_device_list_open(list, 0, &g_device) != HACKRF_SUCCESS) {
        std::cerr << "Failed to open HackRF device 0\n";
        hackrf_device_list_free(list);
        hackrf_exit();
        return EXIT_FAILURE;
    }

    hackrf_set_sample_rate(g_device, sample_rate);
    hackrf_set_freq(g_device, freq_hz);
    hackrf_set_lna_gain(g_device, lna_gain);
    hackrf_set_vga_gain(g_device, vga_gain);

    std::signal(SIGINT, sigint_handler);

    if (hackrf_start_rx(g_device, rx_callback, nullptr) != HACKRF_SUCCESS) {
        std::cerr << "hackrf_start_rx failed\n";
        hackrf_close(g_device);
        hackrf_device_list_free(list);
        hackrf_exit();
        return EXIT_FAILURE;
    }

    // Choose preamble (match TX exactly)
    std::vector<uint8_t> preamble;

    if (preamble_mode == "custom") {
        preamble = preamble_custom_bits();
    } else if (preamble_mode == "barker13") {
        preamble = preamble_barker13_repeat(8);
    } else if (preamble_mode == "pn63") {
        preamble = preamble_mseq(6, /*poly_mask=*/0b000011u, /*seed=*/0x2Fu);
    } else if (preamble_mode == "pn127") {
        preamble = preamble_mseq(7, /*poly_mask=*/0b0001001u, /*seed=*/0x5Fu);
    } else if (preamble_mode.rfind("bytes:", 0) == 0) {
        std::string hex = preamble_mode.substr(6);
        std::vector<uint8_t> b;
        if (!parse_hex_bytes(hex, b)) {
            std::cerr << "Invalid --preamble=bytes:... hex string\n";
            hackrf_close(g_device);
            hackrf_device_list_free(list);
            hackrf_exit();
            if (symsync) symsync_crcf_destroy(symsync);
            return EXIT_FAILURE;
        }
        preamble = bytes_to_bits_msb_first(b);
    } else {
        std::cerr << "Unknown preamble mode: " << preamble_mode << "\n";
        hackrf_close(g_device);
        hackrf_device_list_free(list);
        hackrf_exit();
        if (symsync) symsync_crcf_destroy(symsync);
        return EXIT_FAILURE;
    }

    std::cout << "[View] preamble_mode=" << preamble_mode
              << " preamble_bits=" << preamble.size()
              << " preamble_prefix=";
    print_bits_prefix(preamble, 64);
    std::cout << "\n";

    if (enable_iq_stream) {
        // ring capacity: keep a few frames worth so the view stays stable
        iq_ring_init(std::max<size_t>(iq_points_per_frame * 10, 20000));
        iq_thread_stop.store(false);
        iq_thread = std::thread(iq_sender_thread);
        std::cout << "[IQ] Streaming enabled: udp://" << iq_host << ":" << iq_port
                  << " points=" << iq_points_per_frame << " fps=" << iq_fps << "\n";
    }

    static MuellerMuller mm((int)sps, 32768, 0.05f);
    static CostasLoop costas(0.05f, 0.707f);

    size_t last_processed = 0;
    std::cout << "[View] RX started. Ctrl+C to stop.\n";

    // Buffer sizing:
    // Keep enough for: preamble + header(32) + payload(2048) + crc(16) + margin
    const size_t FRAME_BITS = preamble.size() + 32 + (size_t)EXPECT_LEN_BITS + 16;
    const size_t KEEP_SYMBOLS = FRAME_BITS + 512; // margin
    const size_t KEEP_SAMPS   = KEEP_SYMBOLS * sps;

    Score score;
    auto last_score_print = std::chrono::steady_clock::now();

    while (!stop_rx) {
        std::this_thread::sleep_for(std::chrono::milliseconds(200));

        size_t N = 0;
        {
            std::lock_guard<std::mutex> lock(rx_mutex);
            N = rx_buffer.size();
        }

        if (N <= last_processed + sps * (preamble.size() + 96)) continue;

        std::vector<std::complex<float>> new_samples;
        
        // --- SAFE BUFFER EXTRACTION START ---
        {
            std::lock_guard<std::mutex> lock(rx_mutex);
            N = rx_buffer.size();
            
            // Safety check: ensure last_processed is valid
            size_t start_idx = last_processed;
            if (start_idx > N) start_idx = N;
        
            new_samples.assign(rx_buffer.begin() + start_idx, rx_buffer.end());
        
            // Advance processed pointer to "end"
            last_processed = N;
        
            // Trim buffer to KEEP_SAMPS from the end to prevent memory overflow
            if (rx_buffer.size() > KEEP_SAMPS) {
                size_t drop = rx_buffer.size() - KEEP_SAMPS;
                rx_buffer.erase(rx_buffer.begin(), rx_buffer.begin() + drop);
        
                // We deleted "drop" samples from the front, so shift last_processed back
                if (last_processed >= drop) last_processed -= drop;
                else last_processed = 0;
            }
        }
        // --- SAFE BUFFER EXTRACTION END ---

        // ============================================================
        // NEW: SOFTWARE AGC / NORMALIZATION
        // This scales the input to Avg Power = 1.0 so M&M and Costas work correctly.
        // ============================================================
        float chunk_pwr = 0.0f;
        for (const auto& s : new_samples) {
            chunk_pwr += std::norm(s);
        }
        chunk_pwr /= std::max<size_t>(1, new_samples.size());

        // Update running average (EMA) to avoid jitter
        static float agc_pwr = 0.01f; // Initial small value to prevent div/0
        const float agc_alpha = 0.05f; // Slow updates for stability
        
        // Only update if we actually have signal (avoid amplifying pure noise floor too much)
        if (chunk_pwr > 0.000001f) {
            agc_pwr = (1.0f - agc_alpha) * agc_pwr + agc_alpha * chunk_pwr;
        }

        // Apply scale: target amplitude 1.0 => target power 1.0
        float scale = 1.0f / std::sqrt(agc_pwr);
        
        // Apply to all samples in place
        for (auto& s : new_samples) {
            s *= scale;
        }
        // ============================================================

        std::vector<std::complex<float>> syms;

        if (use_liquid) {
            std::vector<liquid_float_complex> xin(new_samples.size());
            for (size_t i = 0; i < new_samples.size(); i++) {
                xin[i] = liquid_float_complex(new_samples[i].real(), new_samples[i].imag());
            }

            // Estimate output size: input / sps + margin
            std::vector<liquid_float_complex> yout(new_samples.size() / sps + 512);
            unsigned int ny = 0;

            symsync_crcf_execute(symsync,
                                xin.data(), (unsigned int)xin.size(),
                                yout.data(), &ny);

            syms.reserve(ny);
            for (unsigned int i = 0; i < ny; i++) {
                syms.emplace_back(std::real(yout[i]), std::imag(yout[i]));
            }
        }
        
        
        else if (use_mm) {
            syms = mm.process(new_samples);
        } else {
            // Fallback: simple decimation (no timing recovery)
            for (size_t i = 0; i < new_samples.size(); i += sps) {
                syms.push_back(new_samples[i]);
            }
        }

        // ... (rest of the loop: Costas, Power Gate, Decoding) ...
        // Ensure you paste the rest of your original loop here (Costas process, etc.)
        
        syms = costas.process(syms);

        // push latest symbols into live IQ ring (post-Costas)
        iq_ring_push(syms);

        std::cout << "[Main] Captured " << N << " samples, "
                  << syms.size() << " symbols\n";

        // ----- Power gate (Hysteresis + hang) -----
        float pwr = 0.0f;
        for (auto &s : syms) pwr += std::norm(s);
        pwr /= std::max<size_t>(1, syms.size());

        // EMA
        static float pwr_ema = 0.0f;
        // tune alpha here; 0.10 is OK, 0.20 reacts faster
        const float EMA_ALPHA = 0.10f;
        pwr_ema = (1.0f - EMA_ALPHA) * pwr_ema + EMA_ALPHA * pwr;

        // Gate state
        static bool signal_present = false;
        static auto last_on_time = std::chrono::steady_clock::now();

        // Update gate state with hysteresis
        if (!signal_present) {
            if (pwr_ema >= pwr_enter) {
                signal_present = true;
                last_on_time = std::chrono::steady_clock::now();
            }
        } else {
            // If we’re below exit, only close after hang time has elapsed
            if (pwr_ema <= pwr_exit) {
                auto now = std::chrono::steady_clock::now();
                auto ms_since_on = std::chrono::duration_cast<std::chrono::milliseconds>(now - last_on_time).count();
                if (ms_since_on >= pwr_hang_ms) {
                    signal_present = false;
                }
            }
        }

        // Print occasionally so you can tune it
        static int pwr_print_ctr = 0;
        if ((pwr_print_ctr++ % 5) == 0) {
            std::cout << "[PWR] inst=" << pwr << " ema=" << pwr_ema
                      << " gate=" << (signal_present ? "OPEN" : "CLOSED")
                      << " enter=" << pwr_enter << " exit=" << pwr_exit
                      << " hang_ms=" << pwr_hang_ms
                      << "\n";
        }

        // Gate: skip search if closed
        if (!signal_present) {
            continue;
        }
        // -----------------------------------------

        (void)diagnostic_try_stepA(preamble, syms, print_ascii, score, EXPECT_LEN_BITS);

        auto now = std::chrono::steady_clock::now();
        double dt = std::chrono::duration<double>(now - last_score_print).count();
        if (dt >= 1.0) {
            std::string mode_name = use_liquid ? "liquid" : (use_mm ? "mm" : "decim");
            print_score_line(mode_name, score);
            last_score_print = now;
        }
    }

    hackrf_close(g_device);
    hackrf_device_list_free(list);
    hackrf_exit();

    if (symsync) symsync_crcf_destroy(symsync);

    if (enable_iq_stream) {
        iq_thread_stop.store(true);
        if (iq_thread.joinable()) iq_thread.join();
    }

    std::cout << "[View] RX stopped.\n";
    std::string mode_name = use_liquid ? "liquid" : (use_mm ? "mm" : "decim");
    print_score_line(mode_name, score);
    return EXIT_SUCCESS;
}
