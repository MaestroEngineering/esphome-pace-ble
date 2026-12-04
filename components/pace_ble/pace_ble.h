#pragma once
// Read-only ESPHome component for PeiCheng / PACEEX BMSes over BLE (service FFF0).
//
// READ-ONLY: the only GATT write in this component is send_request_(), which writes one
// of the constant read frames in pace_protocol.h::REQUESTS[] to characteristic FFF2 after
// is_allowed_request() re-checks it. There are no switch/number/select/button platforms
// and no actions. (The ESPHome BLE client base itself writes the FFF1 notification
// descriptor to enable notifications; that is not a BMS command.)

#include <string>

#include "esphome/components/ble_client/ble_client.h"
#include "esphome/components/binary_sensor/binary_sensor.h"
#include "esphome/components/sensor/sensor.h"
#include "esphome/components/text_sensor/text_sensor.h"
#include "esphome/core/component.h"

#include "pace_protocol.h"

#ifdef USE_ESP32

namespace esphome {
namespace pace_ble {

namespace espbt = esphome::esp32_ble_tracker;
using pace_proto::Req;

// Entities are grouped by the request that feeds them; a failed request (timeout, RTN
// error, bad CRC, implausible payload) invalidates exactly its group, at once.
enum Group : uint8_t { G_BASIC = 0, G_CELLS, G_STATUS, G_PARAMS, G_INFO, G_COUNT };

static constexpr uint8_t MAX_CELLS = pace_proto::MAX_CELLS;

#define PACE_SENSOR(name) \
 public: \
  void set_##name##_sensor(sensor::Sensor *s) { this->name##_ = s; } \
 protected: \
  sensor::Sensor *name##_{nullptr};

#define PACE_BINARY(name) \
 public: \
  void set_##name##_binary_sensor(binary_sensor::BinarySensor *s) { this->name##_ = s; } \
 protected: \
  binary_sensor::BinarySensor *name##_{nullptr};

#define PACE_TEXT(name) \
 public: \
  void set_##name##_text_sensor(text_sensor::TextSensor *s) { this->name##_ = s; } \
 protected: \
  text_sensor::TextSensor *name##_{nullptr};

class PaceBle : public ble_client::BLEClientNode, public PollingComponent {
 public:
  void setup() override;
  void loop() override;
  void update() override;
  void dump_config() override;
  float get_setup_priority() const override { return setup_priority::DATA; }
  void gattc_event_handler(esp_gattc_cb_event_t event, esp_gatt_if_t gattc_if,
                           esp_ble_gattc_cb_param_t *param) override;

  void set_request_timeout(uint32_t ms) { this->request_timeout_ms_ = ms; }
  void set_params_every(uint16_t n) { this->params_every_ = n; }
  void set_expected_serial(const std::string &s) { this->expected_serial_ = s; }
  void set_cell_voltage_sensor(uint8_t idx, sensor::Sensor *s) { this->cell_voltage_[idx] = s; }
  void set_cell_temperature_sensor(uint8_t idx, sensor::Sensor *s) { this->cell_temperature_[idx] = s; }
  void set_balancing_cell_binary_sensor(uint8_t idx, binary_sensor::BinarySensor *s) { this->balancing_cell_[idx] = s; }

  // G_BASIC (0A01)
  PACE_SENSOR(voltage)
  PACE_SENSOR(current)
  PACE_SENSOR(power)
  PACE_SENSOR(state_of_charge)
  PACE_SENSOR(state_of_health)
  PACE_SENSOR(charge_cycles)
  PACE_SENSOR(remaining_capacity)
  PACE_SENSOR(full_charge_capacity)
  PACE_SENSOR(design_capacity)
  PACE_SENSOR(mosfet_temperature)
  PACE_SENSOR(ambient_temperature)
  // G_CELLS (0A02)
  PACE_SENSOR(cell_count)
  PACE_SENSOR(min_cell_voltage)
  PACE_SENSOR(max_cell_voltage)
  PACE_SENSOR(delta_cell_voltage)
  PACE_SENSOR(average_cell_voltage)
  PACE_SENSOR(min_voltage_cell)
  PACE_SENSOR(max_voltage_cell)
  // G_STATUS (0A03)
  PACE_SENSOR(balancing_cell_count)
  PACE_SENSOR(balancing_bitmask)
  PACE_SENSOR(protection_bitmask)
  PACE_SENSOR(alarm_bitmask)
  PACE_SENSOR(fault_bitmask)
  PACE_BINARY(balancing)
  PACE_BINARY(charge_mosfet)
  PACE_BINARY(discharge_mosfet)
  PACE_BINARY(protection_active)
  PACE_BINARY(alarm_active)
  PACE_BINARY(fault_active)
  PACE_BINARY(cell_overvoltage_protection)
  PACE_BINARY(cell_undervoltage_protection)
  PACE_BINARY(cell_overvoltage_alarm)
  PACE_BINARY(cell_undervoltage_alarm)
  PACE_BINARY(fully_charged)
  PACE_TEXT(active_protections)
  PACE_TEXT(active_alarms)
  PACE_TEXT(active_faults)
  // G_PARAMS (0000, registers 0x0000-0x004D)
  PACE_SENSOR(balance_start_voltage)
  PACE_SENSOR(balance_start_delta)
  PACE_SENSOR(cell_overvoltage_alarm_voltage)
  PACE_SENSOR(cell_overvoltage_protection_voltage)
  PACE_SENSOR(cell_overvoltage_recovery_voltage)
  PACE_SENSOR(cell_overvoltage_protection_delay)
  PACE_SENSOR(cell_undervoltage_alarm_voltage)
  PACE_SENSOR(cell_undervoltage_protection_voltage)
  PACE_SENSOR(cell_undervoltage_recovery_voltage)
  // G_INFO (0001, 0002)
  PACE_TEXT(software_version)
  PACE_TEXT(hardware_version)
  PACE_BINARY(serial_matches)
  // Always valid (never invalidated)
  PACE_BINARY(connected)
  PACE_BINARY(data_valid)
  PACE_SENSOR(crc_errors)

 protected:
  void on_connected_();
  void on_disconnected_();
  void on_notify_(const uint8_t *data, uint16_t len);
  void on_frame_(const pace_proto::Frame &f);
  void start_cycle_();
  void send_request_(Req r);
  void attempt_failed_(const char *why);
  void advance_();
  void invalidate_group_(Group g);
  void invalidate_all_();
  void mark_valid_(Group g);
  void publish_data_valid_();

  void handle_basic_(const pace_proto::Frame &f);
  void handle_cells_(const pace_proto::Frame &f);
  void handle_status_(const pace_proto::Frame &f);
  void handle_params_(const pace_proto::Frame &f);
  void handle_info_(const pace_proto::Frame &f);

  static Group group_of_(Req r);
  static void pub_(sensor::Sensor *s, float v) {
    if (s != nullptr) s->publish_state(v);
  }
  static void pub_(binary_sensor::BinarySensor *s, bool v) {
    if (s != nullptr) s->publish_state(v);
  }
  static void pub_(text_sensor::TextSensor *s, const std::string &v) {
    if (s != nullptr) s->publish_state(v);
  }
  static void nan_(sensor::Sensor *s) {
    if (s != nullptr && !std::isnan(s->state)) s->publish_state(NAN);
  }
  static void inv_(binary_sensor::BinarySensor *s) {
    if (s != nullptr && s->has_state()) s->invalidate_state();
  }
  static void clr_(text_sensor::TextSensor *s) {
    if (s != nullptr && !s->state.empty()) s->publish_state("");
  }

  // config
  uint32_t request_timeout_ms_{3000};
  uint16_t params_every_{10};
  std::string expected_serial_;

  // link
  bool linked_{false};
  uint16_t notify_handle_{0};
  uint16_t write_handle_{0};
  pace_proto::FrameParser parser_;
  uint32_t crc_errors_seen_{0};

  // request cycle
  Req queue_[8]{};
  uint8_t q_len_{0};
  uint8_t q_pos_{0};
  bool cycle_active_{false};
  bool pending_{false};
  uint8_t attempts_{0};
  uint32_t sent_ms_{0};
  uint32_t next_send_ms_{0};
  uint32_t polls_{0};
  bool info_done_{false};

  // state
  bool group_valid_[G_COUNT]{};
  uint32_t group_ok_ms_[G_COUNT]{};
  uint8_t n_cells_{16};

  sensor::Sensor *cell_voltage_[MAX_CELLS]{};
  sensor::Sensor *cell_temperature_[MAX_CELLS]{};
  binary_sensor::BinarySensor *balancing_cell_[MAX_CELLS]{};
};

}  // namespace pace_ble
}  // namespace esphome

#endif  // USE_ESP32
