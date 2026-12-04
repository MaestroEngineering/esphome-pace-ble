// Host test driver: reads hex notification chunks (one per line) from stdin, runs the
// component's parser and decoders, prints one JSON object per decoded frame.
// Build: g++ -std=c++17 -Wall -Wextra -Werror -I../../components tests/host/decode_dump.cpp
#include <cstdio>
#include <iostream>
#include <string>

#include "pace_ble/pace_protocol.h"

using namespace pace_proto;

static std::vector<uint8_t> unhex(const std::string &s) {
  std::vector<uint8_t> v;
  for (size_t i = 0; i + 1 < s.size(); i += 2) v.push_back((uint8_t) std::stoul(s.substr(i, 2), nullptr, 16));
  return v;
}

static void num(const char *k, double v, bool last = false) {
  if (std::isnan(v))
    std::printf("\"%s\":null%s", k, last ? "" : ",");
  else
    std::printf("\"%s\":%.3f%s", k, v, last ? "" : ",");
}

int main() {
  FrameParser p;
  std::string line;
  while (std::getline(std::cin, line)) {
    auto chunk = unhex(line);
    for (auto &f : p.feed(chunk.data(), chunk.size())) {
      std::printf("{\"cmd\":%u,\"rtn\":%u,\"len\":%zu,", f.cmd, f.rtn, f.data.size());
      bool ok = false;
      if (f.cmd == 0x0A01) {
        Basic b;
        ok = decode_basic(f.data, b);
        num("pack_voltage", b.pack_voltage_v); num("current", b.current_a); num("total_voltage", b.total_voltage_v);
        num("remaining", b.remaining_ah); num("full", b.full_ah); num("design", b.design_ah);
        num("soc", b.soc); num("soh", b.soh); num("cycles", b.cycles);
        num("mos_temp", b.mosfet_temp_c); num("amb_temp", b.ambient_temp_c);
        num("max_cell_idx", b.max_cell_idx); num("max_cell_mv", b.max_cell_mv);
        num("min_cell_idx", b.min_cell_idx); num("min_cell_mv", b.min_cell_mv); num("record_id", b.record_id);
      } else if (f.cmd == 0x0A02) {
        Cells c;
        ok = decode_cells(f.data, c);
        std::printf("\"cells\":[");
        for (int i = 0; i < c.count; i++) std::printf("%u%s", c.mv[i], i + 1 < c.count ? "," : "");
        std::printf("],\"temps\":[");
        for (int i = 0; i < c.count; i++)
          std::isnan(c.temp_c[i]) ? std::printf("null%s", i + 1 < c.count ? "," : "")
                                  : std::printf("%.1f%s", c.temp_c[i], i + 1 < c.count ? "," : "");
        std::printf("],");
        num("pack_voltage", c.pack_voltage_v);
      } else if (f.cmd == 0x0A03) {
        Status s;
        ok = decode_status(f.data, s);
        std::string prot, alarm, fault;
        append_names(prot, s.protect1, PROTECT1_NAMES);
        append_names(prot, s.protect2, PROTECT2_NAMES);
        append_names(alarm, s.alarm1, ALARM1_NAMES);
        append_names(alarm, s.alarm2, ALARM2_NAMES);
        append_names(fault, s.fault, FAULT_NAMES);
        std::printf("\"balance\":%u,\"indicator\":%u,\"protection\":\"%s\",\"alarm\":\"%s\",\"fault\":\"%s\",", s.balance,
                    s.indicator, prot.c_str(), alarm.c_str(), fault.c_str());
      } else if (f.cmd == 0x0000) {
        Params pr;
        ok = decode_params(f.data, pr);
        std::printf("\"r0009\":%u,\"r000A\":%u,\"r001C\":%u,\"r001D\":%u,\"r001E\":%u,\"r001B\":%u,", pr.reg[0x09],
                    pr.reg[0x0A], pr.reg[0x1C], pr.reg[0x1D], pr.reg[0x1E], pr.reg[0x1B]);
      } else if (f.cmd == 0x0001 || f.cmd == 0x0002) {
        std::vector<std::string> s;
        ok = f.cmd == 0x0001 ? decode_lp_strings(f.data, 1, 3, s) : decode_lp_strings(f.data, 0, 1, s);
        std::printf("\"strings\":[");
        for (size_t i = 0; i < s.size(); i++) std::printf("\"%s\"%s", s[i].c_str(), i + 1 < s.size() ? "," : "");
        std::printf("],");
      }
      std::printf("\"ok\":%s}\n", ok ? "true" : "false");
    }
  }
  std::printf("{\"crc_errors\":%u,\"framing_errors\":%u}\n", p.crc_errors(), p.framing_errors());
  return 0;
}
