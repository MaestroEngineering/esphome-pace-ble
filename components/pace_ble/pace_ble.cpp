#include "pace_ble.h"

#ifdef USE_ESP32

#include <cstring>

#include "esphome/core/hal.h"
#include "esphome/core/log.h"

namespace esphome {
namespace pace_ble {

static const char *const TAG = "pace_ble";

static constexpr uint16_t SERVICE_UUID = 0xFFF0;
static constexpr uint16_t NOTIFY_UUID = 0xFFF1;
static constexpr uint16_t WRITE_UUID = 0xFFF2;
static constexpr uint32_t GAP_MS = 150;               // pause between requests in a cycle
static constexpr uint8_t ATTEMPTS = 2;                // one retry, then invalidate
static constexpr uint32_t FIRST_POLL_DELAY_MS = 800;  // let the notification descriptor write settle

static const char *req_name(Req r) {
  switch (r) {
    case Req::BASIC: return "0A01 basic";
    case Req::CELLS: return "0A02 cells";
    case Req::STATUS: return "0A03 status";
    case Req::PARAMS: return "0000 params";
    case Req::MCU_INFO: return "0001 versions";
    case Req::SERIAL: return "0002 serial";
    default: return "?";
  }
}

Group PaceBle::group_of_(Req r) {
  switch (r) {
    case Req::BASIC: return G_BASIC;
    case Req::CELLS: return G_CELLS;
    case Req::STATUS: return G_STATUS;
    case Req::PARAMS: return G_PARAMS;
    default: return G_INFO;
  }
}

void PaceBle::setup() {
  this->invalidate_all_();
  pub_(this->connected_, false);
  pub_(this->data_valid_, false);
  pub_(this->crc_errors_, 0.0f);
}

void PaceBle::dump_config() {
  ESP_LOGCONFIG(TAG,
                "PACE BLE (read-only)\n"
                "  Service FFF0, notify FFF1, read requests to FFF2\n"
                "  Request timeout: %u ms, parameters every %u polls\n"
                "  Expected serial configured: %s",
                (unsigned) this->request_timeout_ms_, (unsigned) this->params_every_,
                YESNO(!this->expected_serial_.empty()));
  LOG_UPDATE_INTERVAL(this);
  const uint32_t worst = 6 * (ATTEMPTS * this->request_timeout_ms_ + GAP_MS);
  if (this->get_update_interval() < worst)
    ESP_LOGW(TAG, "  update_interval < worst-case cycle (%u ms); slow cycles are skipped, not queued",
             (unsigned) worst);
}

// ---------------------------------------------------------------- BLE events
void PaceBle::gattc_event_handler(esp_gattc_cb_event_t event, esp_gatt_if_t gattc_if,
                                  esp_ble_gattc_cb_param_t *param) {
  switch (event) {
    case ESP_GATTC_OPEN_EVT:
      if (param->open.status == ESP_GATT_OK) ESP_LOGI(TAG, "Connected, discovering services");
      break;

    case ESP_GATTC_DISCONNECT_EVT:
    case ESP_GATTC_CLOSE_EVT:
      this->on_disconnected_();
      break;

    case ESP_GATTC_SEARCH_CMPL_EVT: {
      // Handles must be taken now: the parent frees its GATT cache once we report ESTABLISHED.
      auto *rx_chr = this->parent()->get_characteristic(SERVICE_UUID, NOTIFY_UUID);  // FFF1
      auto *tx_chr = this->parent()->get_characteristic(SERVICE_UUID, WRITE_UUID);  // FFF2
      if (rx_chr == nullptr || tx_chr == nullptr) {
        ESP_LOGE(TAG, "FFF0/FFF1/FFF2 not found; is this a PeiCheng/PACEEX BMS?");
        break;
      }
      this->notify_handle_ = rx_chr->handle;
      this->write_handle_ = tx_chr->handle;
      const esp_err_t err = this->parent()->register_for_notify(this->notify_handle_);
      if (err != ESP_OK) ESP_LOGW(TAG, "Could not subscribe to FFF1 (error %d)", err);
      break;
    }

    case ESP_GATTC_REG_FOR_NOTIFY_EVT:
      if (param->reg_for_notify.handle != this->notify_handle_) break;
      if (param->reg_for_notify.status != ESP_GATT_OK) {
        ESP_LOGW(TAG, "Notification registration failed: %d", param->reg_for_notify.status);
        break;
      }
      this->node_state = espbt::ClientState::ESTABLISHED;
      this->on_connected_();
      break;

    case ESP_GATTC_NOTIFY_EVT:
      if (param->notify.handle == this->notify_handle_ && param->notify.value_len > 0)
        this->on_notify_(param->notify.value, param->notify.value_len);
      break;

    case ESP_GATTC_WRITE_CHAR_EVT:
      if (param->write.handle == this->write_handle_ && param->write.status != ESP_GATT_OK && this->pending_)
        this->attempt_failed_("write rejected");
      break;

    default:
      break;
  }
}

void PaceBle::on_connected_() {
  ESP_LOGI(TAG, "Link ready");
  this->linked_ = true;
  this->parser_.reset();
  pub_(this->connected_, true);
  this->set_timeout("first_poll", FIRST_POLL_DELAY_MS, [this]() { this->update(); });
}

void PaceBle::on_disconnected_() {
  if (this->linked_) ESP_LOGW(TAG, "Disconnected");
  this->linked_ = false;
  this->notify_handle_ = 0;
  this->write_handle_ = 0;
  this->node_state = espbt::ClientState::IDLE;
  this->cycle_active_ = false;
  this->pending_ = false;
  this->info_done_ = false;
  this->parser_.reset();
  this->cancel_timeout("first_poll");
  this->invalidate_all_();
  pub_(this->connected_, false);
  pub_(this->data_valid_, false);
}

// ---------------------------------------------------------------- polling
void PaceBle::update() {
  const uint32_t now = millis();
  // Backstop against stale values: anything older than 3 poll intervals is invalidated.
  const uint32_t stale_after = 3 * this->get_update_interval();
  for (uint8_t g = 0; g < G_COUNT; g++) {
    if (g == G_INFO || g == G_PARAMS) continue;  // slow-changing, refreshed on their own schedule
    if (this->group_valid_[g] && now - this->group_ok_ms_[g] > stale_after) {
      ESP_LOGW(TAG, "Group %u stale, invalidating", g);
      this->invalidate_group_((Group) g);
    }
  }
  if (this->group_valid_[G_PARAMS] && now - this->group_ok_ms_[G_PARAMS] > stale_after * this->params_every_)
    this->invalidate_group_(G_PARAMS);
  this->publish_data_valid_();

  if (!this->linked_ || this->write_handle_ == 0) return;
  if (this->cycle_active_) {
    ESP_LOGW(TAG, "Previous poll still running; skipping this one");
    return;
  }
  this->start_cycle_();
}

void PaceBle::start_cycle_() {
  this->q_len_ = 0;
  this->queue_[this->q_len_++] = Req::BASIC;
  this->queue_[this->q_len_++] = Req::CELLS;
  this->queue_[this->q_len_++] = Req::STATUS;
  if (this->polls_ % this->params_every_ == 0 || !this->group_valid_[G_PARAMS]) this->queue_[this->q_len_++] = Req::PARAMS;
  if (!this->info_done_) {
    this->queue_[this->q_len_++] = Req::MCU_INFO;
    this->queue_[this->q_len_++] = Req::SERIAL;
  }
  this->polls_++;
  this->q_pos_ = 0;
  this->attempts_ = 0;
  this->pending_ = false;
  this->cycle_active_ = true;
  this->next_send_ms_ = millis();
}

void PaceBle::loop() {
  if (!this->cycle_active_) return;
  const uint32_t now = millis();
  if (this->pending_) {
    if (now - this->sent_ms_ > this->request_timeout_ms_) this->attempt_failed_("timeout");
    return;
  }
  if ((int32_t) (now - this->next_send_ms_) >= 0) this->send_request_(this->queue_[this->q_pos_]);
}

// THE ONLY GATT WRITE IN THIS COMPONENT. Constant, allow-listed read frames to FFF2 only.
void PaceBle::send_request_(Req r) {
  const auto &rf = pace_proto::REQUESTS[(size_t) r];
  if (!pace_proto::is_allowed_request(rf.bytes, rf.len) || this->write_handle_ == 0) {
    ESP_LOGE(TAG, "Refusing to send %s (not an allowed read frame or no link)", req_name(r));
    this->cycle_active_ = false;
    return;
  }
  uint8_t tx[sizeof(rf.bytes)];
  std::memcpy(tx, rf.bytes, rf.len);
  this->parser_.reset();  // a partial frame left from an earlier reply cannot belong to this one
  this->pending_ = true;
  this->sent_ms_ = millis();
  ESP_LOGV(TAG, "-> %s", req_name(r));
  auto status = esp_ble_gattc_write_char(this->parent()->get_gattc_if(), this->parent()->get_conn_id(),
                                         this->write_handle_, rf.len, tx, ESP_GATT_WRITE_TYPE_RSP,
                                         ESP_GATT_AUTH_REQ_NONE);
  if (status != ESP_OK) this->attempt_failed_("write call failed");
}

void PaceBle::attempt_failed_(const char *why) {
  const Req r = this->queue_[this->q_pos_];
  this->pending_ = false;
  this->attempts_++;
  if (this->attempts_ < ATTEMPTS) {
    ESP_LOGD(TAG, "%s: %s, retrying", req_name(r), why);
    this->next_send_ms_ = millis() + GAP_MS;
    return;
  }
  ESP_LOGW(TAG, "%s: %s, giving up for this poll", req_name(r), why);
  if (r == Req::MCU_INFO || r == Req::SERIAL) {
    this->info_done_ = true;  // optional; tried again after the next reconnect
  } else {
    this->invalidate_group_(group_of_(r));
  }
  this->advance_();
}

void PaceBle::advance_() {
  this->pending_ = false;
  this->attempts_ = 0;
  this->q_pos_++;
  if (this->q_pos_ >= this->q_len_) {
    this->cycle_active_ = false;
    this->publish_data_valid_();
    return;
  }
  this->next_send_ms_ = millis() + GAP_MS;
}

// ---------------------------------------------------------------- replies
void PaceBle::on_notify_(const uint8_t *data, uint16_t len) {
  auto frames = this->parser_.feed(data, len);
  const uint32_t crc = this->parser_.crc_errors();
  if (crc != this->crc_errors_seen_) {
    this->crc_errors_seen_ = crc;
    pub_(this->crc_errors_, (float) crc);
    if (this->pending_) {
      // A corrupted reply to the pending request: its values must not stay visible.
      const Req r = this->queue_[this->q_pos_];
      if (r != Req::MCU_INFO && r != Req::SERIAL) this->invalidate_group_(group_of_(r));
      this->attempt_failed_("bad CRC");
    }
  }
  for (auto &f : frames) this->on_frame_(f);
}

void PaceBle::on_frame_(const pace_proto::Frame &f) {
  if (!this->pending_) {
    ESP_LOGD(TAG, "Unsolicited frame %04X ignored", f.cmd);
    return;
  }
  const Req r = this->queue_[this->q_pos_];
  if (f.cmd != pace_proto::REQUESTS[(size_t) r].cmd) {
    ESP_LOGD(TAG, "Frame %04X while waiting for %s; ignored", f.cmd, req_name(r));
    return;
  }
  if (f.rtn != 0) {
    this->attempt_failed_("BMS returned an error code");
    return;
  }
  switch (r) {
    case Req::BASIC: this->handle_basic_(f); break;
    case Req::CELLS: this->handle_cells_(f); break;
    case Req::STATUS: this->handle_status_(f); break;
    case Req::PARAMS: this->handle_params_(f); break;
    default: this->handle_info_(f); break;
  }
}

void PaceBle::handle_basic_(const pace_proto::Frame &f) {
  pace_proto::Basic b;
  if (!pace_proto::decode_basic(f.data, b)) {
    this->invalidate_group_(G_BASIC);
    this->attempt_failed_("implausible 0A01 payload");
    return;
  }
  pub_(this->voltage_, b.pack_voltage_v);
  pub_(this->current_, b.current_a);
  pub_(this->power_, b.pack_voltage_v * b.current_a);
  pub_(this->state_of_charge_, b.soc);
  pub_(this->state_of_health_, b.soh);
  pub_(this->charge_cycles_, b.cycles);
  pub_(this->remaining_capacity_, b.remaining_ah);
  pub_(this->full_charge_capacity_, b.full_ah);
  pub_(this->design_capacity_, b.design_ah);
  pub_(this->mosfet_temperature_, b.mosfet_temp_c);
  pub_(this->ambient_temperature_, b.ambient_temp_c);
  this->mark_valid_(G_BASIC);
  this->advance_();
}

void PaceBle::handle_cells_(const pace_proto::Frame &f) {
  pace_proto::Cells c;
  if (!pace_proto::decode_cells(f.data, c)) {
    this->invalidate_group_(G_CELLS);
    this->attempt_failed_("implausible 0A02 payload");
    return;
  }
  this->n_cells_ = c.count;
  uint16_t lo = 0xFFFF, hi = 0;
  uint8_t lo_i = 0, hi_i = 0;
  uint32_t sum = 0;
  for (uint8_t i = 0; i < MAX_CELLS; i++) {
    if (i >= c.count) {
      nan_(this->cell_voltage_[i]);
      nan_(this->cell_temperature_[i]);
      continue;
    }
    const uint16_t mv = c.mv[i];
    sum += mv;
    if (mv < lo) { lo = mv; lo_i = i + 1; }
    if (mv > hi) { hi = mv; hi_i = i + 1; }
    pub_(this->cell_voltage_[i], mv / 1000.0f);
    pub_(this->cell_temperature_[i], c.temp_c[i]);  // NaN when the slot has no sensor
  }
  pub_(this->cell_count_, (float) c.count);
  pub_(this->min_cell_voltage_, lo / 1000.0f);
  pub_(this->max_cell_voltage_, hi / 1000.0f);
  pub_(this->delta_cell_voltage_, (hi - lo) / 1000.0f);
  pub_(this->average_cell_voltage_, sum / 1000.0f / c.count);
  pub_(this->min_voltage_cell_, lo_i);
  pub_(this->max_voltage_cell_, hi_i);
  this->mark_valid_(G_CELLS);
  this->advance_();
}

void PaceBle::handle_status_(const pace_proto::Frame &f) {
  pace_proto::Status s;
  if (!pace_proto::decode_status(f.data, s)) {
    this->invalidate_group_(G_STATUS);
    this->attempt_failed_("short 0A03 payload");
    return;
  }
  const uint8_t n = this->n_cells_ ? this->n_cells_ : 16;
  const uint32_t mask = n >= 32 ? s.balance : (s.balance & ((1u << n) - 1));
  uint8_t bal = 0;
  for (uint8_t i = 0; i < MAX_CELLS; i++) {
    if (i < n) {
      const bool on = mask >> i & 1;
      bal += on;
      pub_(this->balancing_cell_[i], on);
    } else {
      inv_(this->balancing_cell_[i]);
    }
  }
  const uint8_t protect2 = s.protect2 & 0x7F;  // bit 7 = "fully charged" status, not a protection
  pub_(this->balancing_cell_count_, bal);
  pub_(this->balancing_bitmask_, (float) mask);
  pub_(this->protection_bitmask_, (float) (s.protect1 | protect2 << 8));
  pub_(this->alarm_bitmask_, (float) (s.alarm1 | s.alarm2 << 8));
  pub_(this->fault_bitmask_, (float) s.fault);
  pub_(this->balancing_, bal > 0);
  pub_(this->charge_mosfet_, (s.indicator >> 1 & 1) != 0);
  pub_(this->discharge_mosfet_, (s.indicator >> 2 & 1) != 0);
  pub_(this->protection_active_, (s.protect1 | protect2) != 0);
  pub_(this->alarm_active_, (s.alarm1 | s.alarm2) != 0);
  pub_(this->fault_active_, s.fault != 0);
  pub_(this->cell_overvoltage_protection_, (s.protect1 & 0x01) != 0);
  pub_(this->cell_undervoltage_protection_, (s.protect1 & 0x02) != 0);
  pub_(this->cell_overvoltage_alarm_, (s.alarm1 & 0x01) != 0);
  pub_(this->cell_undervoltage_alarm_, (s.alarm1 & 0x02) != 0);
  pub_(this->fully_charged_, (s.protect2 & 0x80) != 0);
  std::string prot, alarm, fault;
  pace_proto::append_names(prot, s.protect1, pace_proto::PROTECT1_NAMES);
  pace_proto::append_names(prot, s.protect2, pace_proto::PROTECT2_NAMES);
  pace_proto::append_names(alarm, s.alarm1, pace_proto::ALARM1_NAMES);
  pace_proto::append_names(alarm, s.alarm2, pace_proto::ALARM2_NAMES);
  pace_proto::append_names(fault, s.fault, pace_proto::FAULT_NAMES);
  pub_(this->active_protections_, prot.empty() ? std::string("none") : prot);
  pub_(this->active_alarms_, alarm.empty() ? std::string("none") : alarm);
  pub_(this->active_faults_, fault.empty() ? std::string("none") : fault);
  this->mark_valid_(G_STATUS);
  this->advance_();
}

void PaceBle::handle_params_(const pace_proto::Frame &f) {
  pace_proto::Params p;
  if (!pace_proto::decode_params(f.data, p)) {
    this->invalidate_group_(G_PARAMS);
    this->attempt_failed_("unexpected parameter block");
    return;
  }
  pub_(this->balance_start_voltage_, p.reg[0x09] / 1000.0f);
  pub_(this->balance_start_delta_, p.reg[0x0A] / 1000.0f);
  pub_(this->cell_overvoltage_protection_delay_, p.reg[0x1B] * 0.1f);
  pub_(this->cell_overvoltage_alarm_voltage_, p.reg[0x1C] / 1000.0f);
  pub_(this->cell_overvoltage_protection_voltage_, p.reg[0x1D] / 1000.0f);
  pub_(this->cell_overvoltage_recovery_voltage_, p.reg[0x1E] / 1000.0f);
  pub_(this->cell_undervoltage_alarm_voltage_, p.reg[0x21] / 1000.0f);
  pub_(this->cell_undervoltage_protection_voltage_, p.reg[0x22] / 1000.0f);
  pub_(this->cell_undervoltage_recovery_voltage_, p.reg[0x23] / 1000.0f);
  this->mark_valid_(G_PARAMS);
  this->advance_();
}

void PaceBle::handle_info_(const pace_proto::Frame &f) {
  std::vector<std::string> s;
  if (f.cmd == 0x0001) {
    if (pace_proto::decode_lp_strings(f.data, 1, 3, s)) {
      pub_(this->software_version_, s[0]);
      pub_(this->hardware_version_, s[2]);
    }
  } else if (pace_proto::decode_lp_strings(f.data, 0, 1, s)) {
    // The serial itself is not published or logged; only whether it matches.
    if (!this->expected_serial_.empty()) {
      const bool match = s[0] == this->expected_serial_;
      pub_(this->serial_matches_, match);
      if (!match) ESP_LOGW(TAG, "Serial reported by the BMS does not match expected_serial");
    }
  }
  this->group_valid_[G_INFO] = true;
  if (f.cmd == 0x0002) this->info_done_ = true;
  this->advance_();
}

// ---------------------------------------------------------------- validity
void PaceBle::mark_valid_(Group g) {
  this->group_valid_[g] = true;
  this->group_ok_ms_[g] = millis();
}

void PaceBle::publish_data_valid_() {
  const bool ok = this->linked_ && this->group_valid_[G_BASIC] && this->group_valid_[G_CELLS] && this->group_valid_[G_STATUS];
  if (this->data_valid_ != nullptr && (!this->data_valid_->has_state() || this->data_valid_->state != ok))
    this->data_valid_->publish_state(ok);
}

void PaceBle::invalidate_group_(Group g) {
  this->group_valid_[g] = false;
  switch (g) {
    case G_BASIC:
      for (auto *s : {this->voltage_, this->current_, this->power_, this->state_of_charge_, this->state_of_health_,
                      this->charge_cycles_, this->remaining_capacity_, this->full_charge_capacity_,
                      this->design_capacity_, this->mosfet_temperature_, this->ambient_temperature_})
        nan_(s);
      break;
    case G_CELLS:
      for (uint8_t i = 0; i < MAX_CELLS; i++) {
        nan_(this->cell_voltage_[i]);
        nan_(this->cell_temperature_[i]);
      }
      for (auto *s : {this->cell_count_, this->min_cell_voltage_, this->max_cell_voltage_,
                      this->delta_cell_voltage_, this->average_cell_voltage_, this->min_voltage_cell_,
                      this->max_voltage_cell_})
        nan_(s);
      break;
    case G_STATUS:
      for (uint8_t i = 0; i < MAX_CELLS; i++) inv_(this->balancing_cell_[i]);
      for (auto *s : {this->balancing_cell_count_, this->balancing_bitmask_, this->protection_bitmask_,
                      this->alarm_bitmask_, this->fault_bitmask_})
        nan_(s);
      for (auto *b : {this->balancing_, this->charge_mosfet_, this->discharge_mosfet_, this->protection_active_,
                      this->alarm_active_, this->fault_active_, this->cell_overvoltage_protection_,
                      this->cell_undervoltage_protection_, this->cell_overvoltage_alarm_,
                      this->cell_undervoltage_alarm_, this->fully_charged_})
        inv_(b);
      for (auto *t : {this->active_protections_, this->active_alarms_, this->active_faults_}) clr_(t);
      break;
    case G_PARAMS:
      for (auto *s : {this->balance_start_voltage_, this->balance_start_delta_,
                      this->cell_overvoltage_alarm_voltage_, this->cell_overvoltage_protection_voltage_,
                      this->cell_overvoltage_recovery_voltage_, this->cell_overvoltage_protection_delay_,
                      this->cell_undervoltage_alarm_voltage_, this->cell_undervoltage_protection_voltage_,
                      this->cell_undervoltage_recovery_voltage_})
        nan_(s);
      break;
    case G_INFO:
      inv_(this->serial_matches_);
      clr_(this->software_version_);
      clr_(this->hardware_version_);
      break;
    default:
      break;
  }
}

void PaceBle::invalidate_all_() {
  for (uint8_t g = 0; g < G_COUNT; g++) this->invalidate_group_((Group) g);
}

}  // namespace pace_ble
}  // namespace esphome

#endif  // USE_ESP32
