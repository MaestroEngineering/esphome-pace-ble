#pragma once
// PeiCheng / PACEEX BMS BLE protocol: framing, fixed read requests, parser, decoders.
// Dependency-free C++17 so it can be unit-tested on a host (tests/host).
//
// READ-ONLY BY CONSTRUCTION: the only frames that exist here are the constant read
// requests in REQUESTS[] (bit 15 of the command clear, exact bytes precomputed and
// checked by tests against the reference allow-list). There is no frame builder.
//
// Field map and evidence labels: see PROTOCOL.md in the analysis repository.

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <string>
#include <vector>


namespace pace_proto {

static constexpr uint8_t HEAD = 0x9A;
static constexpr uint8_t TAIL = 0x9D;
static constexpr size_t MIN_FRAME = 11;    // head src dst cmd(2) rtn len(2) crc(2) tail
static constexpr size_t MAX_PAYLOAD = 512;  // largest expected reply: params, 160 bytes
static constexpr uint16_t WRITE_BIT = 0x8000;
static constexpr size_t MAX_CELLS = 32;

inline uint16_t crc16_modbus(const uint8_t *d, size_t n) {
  uint16_t crc = 0xFFFF;
  for (size_t i = 0; i < n; i++) {
    crc ^= d[i];
    for (int b = 0; b < 8; b++) crc = (crc & 1) ? (uint16_t) ((crc >> 1) ^ 0xA001) : (uint16_t) (crc >> 1);
  }
  return crc;
}

// ---------------------------------------------------------------- read requests
enum class Req : uint8_t { BASIC, CELLS, STATUS, PARAMS, MCU_INFO, SERIAL, COUNT };

struct ReqFrame {
  uint16_t cmd;
  uint8_t len;
  uint8_t bytes[15];
};

// Exact bytes, identical to the Phase-3 tool's allow-list (checked by tests/test_frames.py).
static constexpr ReqFrame REQUESTS[(size_t) Req::COUNT] = {
    {0x0A01, 13, {0x9A, 0x00, 0x00, 0x0A, 0x01, 0x00, 0x00, 0x02, 0x01, 0x01, 0x1B, 0x9C, 0x9D}},  // pack basic, pack 1
    {0x0A02, 13, {0x9A, 0x00, 0x00, 0x0A, 0x02, 0x00, 0x00, 0x02, 0x01, 0x01, 0x28, 0x9C, 0x9D}},  // cells/temps, pack 1
    {0x0A03, 13, {0x9A, 0x00, 0x00, 0x0A, 0x03, 0x00, 0x00, 0x02, 0x01, 0x01, 0xF9, 0x9D, 0x9D}},  // status, pack 1
    {0x0000, 15, {0x9A, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x04, 0x00, 0x00, 0x00, 0x4E, 0x6F, 0xCE, 0x9D}},  // regs 0000-004D
    {0x0001, 11, {0x9A, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0xE4, 0xC8, 0x9D}},  // versions
    {0x0002, 11, {0x9A, 0x00, 0x00, 0x00, 0x02, 0x00, 0x00, 0x00, 0xA0, 0xC8, 0x9D}},  // label serial
};

// Defence in depth before anything goes on air: well-formed, CRC ok, read (bit 15 clear),
// and byte-for-byte one of REQUESTS[].
inline bool is_allowed_request(const uint8_t *f, size_t n) {
  if (n < MIN_FRAME || f[0] != HEAD || f[n - 1] != TAIL) return false;
  const uint16_t cmd = (uint16_t) (f[3] << 8 | f[4]);
  const size_t len = (size_t) (f[6] << 8 | f[7]);
  if ((cmd & WRITE_BIT) || len + MIN_FRAME != n) return false;
  if (crc16_modbus(f, n - 3) != (uint16_t) (f[n - 3] << 8 | f[n - 2])) return false;
  for (const auto &r : REQUESTS)
    if (r.len == n && std::memcmp(r.bytes, f, n) == 0) return true;
  return false;
}

// ---------------------------------------------------------------- parser
struct Frame {
  uint16_t cmd{0};
  uint8_t rtn{0};
  std::vector<uint8_t> data;
};

class FrameParser {
 public:
  // Feeds a notification chunk; returns complete, CRC-valid frames.
  std::vector<Frame> feed(const uint8_t *chunk, size_t n) {
    std::vector<Frame> out;
    buf_.insert(buf_.end(), chunk, chunk + n);
    for (;;) {
      size_t start = 0;
      while (start < buf_.size() && buf_[start] != HEAD) start++;
      if (start) {
        noise_bytes_ += start;
        buf_.erase(buf_.begin(), buf_.begin() + start);
      }
      if (buf_.size() < MIN_FRAME) return out;
      const size_t len = (size_t) (buf_[6] << 8 | buf_[7]);
      if (len > MAX_PAYLOAD) {
        framing_errors_++;
        buf_.erase(buf_.begin());
        continue;
      }
      const size_t total = len + MIN_FRAME;
      if (buf_.size() < total) {
        // A noise 0x9A can claim a long length; skip to a later complete valid frame if present.
        size_t nxt = later_valid_frame_();
        if (nxt == 0) return out;
        framing_errors_++;
        buf_.erase(buf_.begin(), buf_.begin() + nxt);
        continue;
      }
      if (buf_[total - 1] != TAIL) {
        framing_errors_++;
        buf_.erase(buf_.begin());
        continue;
      }
      if (crc16_modbus(buf_.data(), total - 3) != (uint16_t) (buf_[total - 3] << 8 | buf_[total - 2])) {
        crc_errors_++;
        buf_.erase(buf_.begin());
        continue;
      }
      Frame f;
      f.cmd = (uint16_t) (buf_[3] << 8 | buf_[4]);
      f.rtn = buf_[5];
      f.data.assign(buf_.begin() + 8, buf_.begin() + (long) (total - 3));
      out.push_back(std::move(f));
      buf_.erase(buf_.begin(), buf_.begin() + (long) total);
    }
  }
  void reset() { buf_.clear(); }
  uint32_t crc_errors() const { return crc_errors_; }
  uint32_t framing_errors() const { return framing_errors_; }
  uint32_t noise_bytes() const { return noise_bytes_; }

 protected:
  size_t later_valid_frame_() const {
    for (size_t i = 1; i + MIN_FRAME <= buf_.size(); i++) {
      if (buf_[i] != HEAD) continue;
      const size_t total = (size_t) (buf_[i + 6] << 8 | buf_[i + 7]) + MIN_FRAME;
      if (i + total > buf_.size() || buf_[i + total - 1] != TAIL) continue;
      if (crc16_modbus(&buf_[i], total - 3) == (uint16_t) (buf_[i + total - 3] << 8 | buf_[i + total - 2])) return i;
    }
    return 0;
  }
  std::vector<uint8_t> buf_;
  uint32_t crc_errors_{0};
  uint32_t framing_errors_{0};
  uint32_t noise_bytes_{0};
};

// ---------------------------------------------------------------- decoders
inline uint16_t u16(const std::vector<uint8_t> &d, size_t o) { return (uint16_t) (d[o] << 8 | d[o + 1]); }
inline int16_t s16(const std::vector<uint8_t> &d, size_t o) { return (int16_t) u16(d, o); }
inline uint32_t u32(const std::vector<uint8_t> &d, size_t o) {
  return (uint32_t) d[o] << 24 | (uint32_t) d[o + 1] << 16 | (uint32_t) d[o + 2] << 8 | d[o + 3];
}
inline float k10_to_c(uint16_t raw) { return raw == 0 ? NAN : (raw - 2730) / 10.0f; }

// 0A01 pack basic: 43 bytes (base), 55 or 61 (high words appended). CONFIRMED: base43 on this BMS.
struct Basic {
  uint8_t record_id{0};  // NOT the pack number (is 2 on the test battery); unused
  uint8_t layout{0};     // 43 / 55 / 61
  float current_a{NAN}, pack_voltage_v{NAN}, total_voltage_v{NAN};
  float remaining_ah{NAN}, full_ah{NAN}, design_ah{NAN};
  uint8_t soc{0}, soh{0};
  uint16_t cycles{0};
  uint8_t max_temp_idx{0}, min_temp_idx{0}, max_cell_idx{0}, min_cell_idx{0};
  float max_temp_c{NAN}, min_temp_c{NAN}, mosfet_temp_c{NAN}, ambient_temp_c{NAN};
  uint16_t max_cell_mv{0}, min_cell_mv{0};
};

inline bool decode_basic(const std::vector<uint8_t> &d, Basic &b) {
  const size_t n = d.size();
  if (n != 43 && n != 55 && n != 61) return false;
  b.record_id = d[0];
  b.layout = (uint8_t) n;
  uint32_t pv = u16(d, 3), rem = u16(d, 5), full = u16(d, 7), des = u16(d, 9), tv = u16(d, 23);
  int32_t pack_i = s16(d, 1), cur = s16(d, 25);
  if (n >= 55) {
    pack_i = (int32_t) u32(d, 43);
    pv |= (uint32_t) u16(d, 47) << 16;
    rem |= (uint32_t) u16(d, 49) << 16;
    full |= (uint32_t) u16(d, 51) << 16;
    des |= (uint32_t) u16(d, 53) << 16;
  }
  if (n == 61) {
    int32_t ext = (int32_t) u32(d, 55);
    if (ext != 0) cur = ext;
    tv |= (uint32_t) u16(d, 59) << 16;
  }
  (void) cur;  // the "current" field at 25; pack current at 1 is used (identical on the test battery)
  b.current_a = pack_i / 100.0f;
  b.pack_voltage_v = pv / 100.0f;
  b.total_voltage_v = tv / 100.0f;
  b.remaining_ah = rem / 100.0f;
  b.full_ah = full / 100.0f;
  b.design_ah = des / 100.0f;
  b.soc = d[11];
  b.soh = d[12];
  b.cycles = u16(d, 13);
  b.max_temp_idx = d[27];
  b.max_temp_c = k10_to_c(u16(d, 28));
  b.min_temp_idx = d[30];
  b.min_temp_c = k10_to_c(u16(d, 31));
  b.mosfet_temp_c = k10_to_c(u16(d, 33));
  b.ambient_temp_c = k10_to_c(u16(d, 35));
  b.max_cell_idx = d[37];
  b.max_cell_mv = u16(d, 38);
  b.min_cell_idx = d[40];
  b.min_cell_mv = u16(d, 41);
  return b.soc <= 100 && b.soh <= 100;
}

// 0A02 cells: record_id, pack voltage, N, N x (mV, temp 0.1 K; 0 = no sensor). CONFIRMED.
struct Cells {
  uint8_t count{0};
  float pack_voltage_v{NAN};
  uint16_t mv[MAX_CELLS]{};
  float temp_c[MAX_CELLS]{};
};

inline bool decode_cells(const std::vector<uint8_t> &d, Cells &c) {
  if (d.size() < 4) return false;
  const uint8_t n = d[3];
  if (n == 0 || n > MAX_CELLS || d.size() < 4u + 4u * n) return false;
  c.count = n;
  c.pack_voltage_v = u16(d, 1) / 100.0f;
  for (uint8_t i = 0; i < n; i++) {
    c.mv[i] = u16(d, 4 + 4 * i);
    c.temp_c[i] = k10_to_c(u16(d, 6 + 4 * i));
    if (c.mv[i] < 1000 || c.mv[i] > 5000) return false;  // implausible for LiFePO4: reject the frame
  }
  return true;
}

// 0A03 status, 13 bytes. Bit maps FROM CODE (vendor SecondDataAnalysisHelper); OV bits CONFIRMED.
struct Status {
  uint8_t protect1{0}, protect2{0}, indicator{0}, control{0}, fault{0}, alarm1{0}, alarm2{0}, cert{0};
  uint32_t balance{0};  // bit 0 = cell 1
};

inline bool decode_status(const std::vector<uint8_t> &d, Status &s) {
  if (d.size() < 13) return false;
  s.protect1 = d[1];
  s.protect2 = d[2];
  s.indicator = d[3];
  s.control = d[4];
  s.fault = d[5];
  s.balance = (uint32_t) d[6] | (uint32_t) d[7] << 8 | (uint32_t) d[8] << 16 | (uint32_t) d[9] << 24;
  s.alarm1 = d[10];
  s.alarm2 = d[11];
  s.cert = d[12];
  return true;
}

static const char *const PROTECT1_NAMES[8] = {"cell OV", "cell UV", "pack OV", "pack UV",
                                              "charge OC", "discharge OC", "short circuit", "charger high voltage"};
static const char *const PROTECT2_NAMES[8] = {"charge OT", "discharge OT", "charge UT", "discharge UT",
                                              "MOSFET OT", "ambient OT", "ambient UT", nullptr /* fully charged */};
static const char *const ALARM1_NAMES[8] = {"cell OV", "cell UV", "pack OV", "pack UV",
                                            "charge OC", "discharge OC", "parallel address conflict", nullptr};
static const char *const ALARM2_NAMES[8] = {"charge OT", "discharge OT", "charge UT", "discharge UT",
                                            "ambient OT", "ambient UT", "MOSFET OT", "low SOC"};
static const char *const FAULT_NAMES[8] = {"charge MOSFET", "discharge MOSFET", "temperature sensor", "bit 3 (unknown)",
                                           "cell", "sampling chip", "current limiter", "heater"};

inline void append_names(std::string &out, uint8_t bits, const char *const names[8]) {
  for (int i = 0; i < 8; i++) {
    if (!(bits >> i & 1) || names[i] == nullptr) continue;
    if (!out.empty()) out += ", ";
    out += names[i];
  }
}

// 0000 batch read of registers 0x0000..0x004D. CONFIRMED layout: start(2) count(2) u16 x count.
static constexpr uint16_t PARAM_COUNT = 0x4E;
struct Params {
  uint16_t reg[PARAM_COUNT]{};
};

inline bool decode_params(const std::vector<uint8_t> &d, Params &p) {
  if (d.size() < 4 || u16(d, 0) != 0x0000 || u16(d, 2) != PARAM_COUNT || d.size() != 4u + 2u * PARAM_COUNT) return false;
  for (uint16_t i = 0; i < PARAM_COUNT; i++) p.reg[i] = u16(d, 4 + 2 * i);
  return true;
}

// Length-prefixed ASCII strings (0001: byte 0, then SW / internal SW / HW; 0002: label serial). CONFIRMED.
inline std::string trim_ascii(const uint8_t *p, size_t n) {
  std::string s;
  for (size_t i = 0; i < n && p[i] != 0; i++) s += (p[i] >= 0x20 && p[i] < 0x7F) ? (char) p[i] : '?';
  while (!s.empty() && s.back() == ' ') s.pop_back();
  return s;
}

inline bool decode_lp_strings(const std::vector<uint8_t> &d, size_t start, size_t count, std::vector<std::string> &out) {
  size_t i = start;
  while (out.size() < count) {
    if (i >= d.size()) return false;
    const size_t n = d[i];
    if (i + 1 + n > d.size()) return false;
    out.push_back(trim_ascii(&d[i + 1], n));
    i += 1 + n;
  }
  return true;
}

}  // namespace pace_proto
