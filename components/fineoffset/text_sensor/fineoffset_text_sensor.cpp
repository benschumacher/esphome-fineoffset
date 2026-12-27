#include "fineoffset_text_sensor.h"
#include "esphome/core/log.h"

namespace esphome {
namespace fineoffset {

static const char* const TAG = "fineoffset.text_sensor";

void FineOffsetTextSensor::setup() { ESP_LOGCONFIG(TAG, "Setting up FineOffset Text Sensor..."); }

void FineOffsetTextSensor::dump_config() {
    ESP_LOGCONFIG(TAG, "FineOffset Text Sensor:");
    ESP_LOGCONFIG(TAG, "  Sensor Type: %d", static_cast<int>(this->sensor_type_));
    LOG_UPDATE_INTERVAL(this);
}

void FineOffsetTextSensor::update() {
    if (this->parent_ == nullptr) {
        ESP_LOGW(TAG, "No parent set for text sensor");
        return;
    }

    if (this->sensor_type_ == FineOffsetTextSensorType::Unknown) {
        char list_buf[config::HEARD_LIST_BUF_SIZE];
        this->parent_->format_heard_list(list_buf, sizeof(list_buf));
        // Stay unpublished until something is heard; say "none" once everything has aged out
        const char* list = list_buf[0] != '\0' ? list_buf : "none";
        if ((list_buf[0] != '\0' || this->has_state()) && this->state != list) {
            this->publish_state(list);
        }
        return;
    }

    auto state_guard = this->parent_->get_last_state(this->sensor_type_);
    if (state_guard.has_value()) {
        const auto& state = state_guard->get();
        char state_buf[FineOffsetState::STR_BUF_SIZE];
        state.str(state_buf, sizeof(state_buf));
        if (this->state != state_buf) {
            this->publish_state(state_buf);
        }
    }
}

}  // namespace fineoffset
}  // namespace esphome