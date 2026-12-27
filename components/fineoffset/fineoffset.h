#pragma once

#include <esp_types.h>

#include <atomic>
#include <bitset>
#include <optional>

#include "esphome/core/component.h"
#include "esphome/core/defines.h"
#include "esphome/core/gpio.h"
#include "esphome/core/hal.h"
#include "esphome/core/helpers.h"

#ifdef USE_FINEOFFSET_SENSOR
#include "esphome/components/sensor/sensor.h"
#endif
#ifdef USE_FINEOFFSET_TEXT_SENSOR
#include "esphome/components/text_sensor/text_sensor.h"
#endif

namespace esphome {
// InternalGPIOPin comes from esphome/core/gpio.h. Don't forward-declare it: since ESPHome 2026.11 it is a
// platform type alias (e.g. esp32::ESP32InternalGPIOPin), and `class InternalGPIOPin;` no longer compiles.
namespace sensor {
class Sensor;
}
namespace text_sensor {
class TextSensor;
}
namespace fineoffset {

// Configuration constants for memory allocation and timing
namespace config {
static constexpr size_t MAX_RECENT_STATES = 10;                // Circular buffer size for recent sensor readings
static constexpr size_t MAX_SENSOR_IDS = 256;                  // Maximum number of sensor IDs (8-bit addressing)
static constexpr uint32_t DIAGNOSTIC_LOG_INTERVAL_MS = 60000;  // Diagnostic logging interval
static constexpr uint32_t HEARD_WINDOW_MS = 30 * 60 * 1000;    // Silent IDs drop off the heard list after this
static constexpr uint8_t HEARD_MIN_PACKETS = 2;                // Filters noise that happens to pass the 8-bit CRC
static constexpr size_t HEARD_LIST_BUF_SIZE = 256;             // Home Assistant caps a state at 255 characters
}  // namespace config

// RAII helper for automatic consumed state tracking
// Note: Stores reference to data, so original data must outlive the guard.
// This is safe because we only reference persistent state arrays (sensor_states_, states_, etc.)
template<typename T> class ConsumedStateGuard {
   public:
    ConsumedStateGuard(const T& data, bool* consumed_flag) : data_(data), consumed_flag_(consumed_flag) {}
    ~ConsumedStateGuard() {
        if (consumed_flag_)
            *consumed_flag_ = true;
    }

    // Move-only semantics
    ConsumedStateGuard(const ConsumedStateGuard&) = delete;
    ConsumedStateGuard& operator=(const ConsumedStateGuard&) = delete;
    ConsumedStateGuard(ConsumedStateGuard&& other) noexcept : data_(other.data_), consumed_flag_(other.consumed_flag_) {
        other.consumed_flag_ = nullptr;
    }

    const T& get() const { return data_; }

   private:
    const T& data_;  // Reference instead of copy - saves 52 bytes per call
    bool* consumed_flag_;
};

class FineOffsetComponent;

#ifdef USE_FINEOFFSET_TEXT_SENSOR
enum class FineOffsetTextSensorType : uint8_t;
#endif

using byte = uint8_t;

#ifdef USE_FINEOFFSET_SENSOR
using FineOffsetChild = Parented<FineOffsetComponent>;
#endif

struct FineOffsetState {
    FineOffsetState() = default;
    FineOffsetState(byte packet[5]);

    // Minimum buffer sizes for str() and debug_str()
    static constexpr size_t STR_BUF_SIZE = 96;
    static constexpr size_t DEBUG_STR_BUF_SIZE = 160;

    void str(char* buf, size_t len) const;
    void debug_str(char* buf, size_t len) const;  // Detailed debug string with raw packet
    [[nodiscard]] constexpr bool is_plausible() const {
        return humidity <= 100 && temperature >= -400 && temperature <= 800;  // -40.0°C to 80.0°C (in 0.1°C units)
    }

    // Optimized memory layout: 16 bytes total (down from ~52 bytes)
    // Sensor ID is 8-bit (0-255), temperature range -400 to 800 fits in int16_t
    uint8_t sensor_id{0};               // 1 byte: sensor ID (0-255)
    int16_t temperature{0};             // 2 bytes: temperature in 0.1°C units (-40.0°C to 80.0°C)
    uint8_t humidity{0};                // 1 byte: humidity 0-100%
    bool valid{false};                  // 1 byte: CRC validation result
    bool plausible{false};              // 1 byte: plausibility check result
    byte raw_packet[5]{0, 0, 0, 0, 0};  // 5 bytes: raw packet for debugging
    // Total: 11 bytes + 5 bytes padding = 16 bytes (with alignment)

    static uint8_t crc8ish(const byte data[], uint8_t len) {
        uint8_t crc = 0;
        uint8_t addr = 0;
        // Indicated changes are from reference CRC-8 function in OneWire library
        while (len--) {
            uint8_t inbyte = data[addr++];
            for (uint8_t i = 8; i; i--) {
                uint8_t mix = (crc ^ inbyte) & 0x80;  // changed from & 0x01
                crc <<= 1;                            // changed from right shift
                if (mix)
                    crc ^= 0x31;  // changed from 0x8C;
                inbyte <<= 1;     // changed from right shift
            }
        }
        return crc;
    }
};

// FineOffsetStore handles ISR-based signal processing and state management
class FineOffsetStore {
   public:
    FineOffsetStore(FineOffsetComponent* parent);

    void setup(InternalGPIOPin* pin) {
        pin->pin_mode(gpio::FLAG_INPUT);
        pin->setup();
        pin->attach_interrupt(&FineOffsetStore::intr_cb, this, gpio::INTERRUPT_ANY_EDGE);
        this->pin_ = pin->to_isr();
    }
    [[nodiscard]] bool accept();
    [[nodiscard]] bool ready() {
        return (this->have_sensor_data_.load(std::memory_order_relaxed) != 0 ||
                this->has_pending_state_.load(std::memory_order_relaxed));
    }
    void record_state();

    [[nodiscard]] std::optional<ConsumedStateGuard<FineOffsetState>> get_state_for_sensor_no(uint32_t sensor_id) {
        if (sensor_id >= config::MAX_SENSOR_IDS || !this->sensor_states_valid_[sensor_id]) {
            return std::nullopt;
        }
        return ConsumedStateGuard<FineOffsetState>(this->sensor_states_[sensor_id],
                                                   &this->sensor_states_consumed_[sensor_id]);
    }
#ifdef USE_FINEOFFSET_TEXT_SENSOR
    [[nodiscard]] std::optional<ConsumedStateGuard<FineOffsetState>> get_last_state(FineOffsetTextSensorType type);
#endif
    // Periodic cleanup of consumed data (called every 60s for data freshness)
    void periodic_cleanup() { this->reset(); }

    // Manual reset for full cleanup (for testing/debugging)
    void reset() {
        // Clear consumed data to maintain data freshness
        for (size_t i = 0; i < config::MAX_SENSOR_IDS; ++i) {
            if (this->sensor_states_consumed_[i]) {
                this->sensor_states_valid_[i] = false;
                this->sensor_states_consumed_[i] = false;
            }
        }

        if (this->last_bad_consumed_) {
            this->has_last_bad_ = false;
            this->last_bad_consumed_ = false;
        }

        // Clear the circular buffer (not sensor-specific)
        this->states_count_ = 0;
        this->states_head_ = 0;
    }

    static void intr_cb(FineOffsetStore* arg);

   protected:
    friend class FineOffsetComponent;

    FineOffsetStore() = delete;
    FineOffsetStore(const FineOffsetStore&) = delete;

    /// Pulse/bit decoder state for one receiver. Touched only by intr_cb(); the main loop must not access it.
    struct DecoderState {
        uint32_t edge_timestamps[3]{0, 0, 0};  // micros() of recent edges
        bool skip{true};                       // ignore the next edge (startup, or after a too-short pulse)
        byte flags{0x00};                      // decoder_flags bits for the current pulse
        bool accept{false};                    // a whole packet has been collected
        byte packet_state{0};                  // 1 = looking for preamble, 2 = collecting bits
        byte packet[5]{0, 0, 0, 0, 0};         // packet being assembled
        bool valid{false};                     // CRC result of the last packet
        byte sampling_state{0};                // 0 = waiting for a pulse, 1 = checking the idle after it
        byte packet_no{0};                     // byte index into packet
        byte bit_no{0};                        // bit index within that byte
        byte history{0x01};                    // shift register for preamble detection
    };
    static_assert(sizeof(DecoderState) == 28);
    DecoderState decoder_{};

    FineOffsetComponent* parent_;
    ISRInternalGPIOPin pin_;

    std::atomic<byte> wh2_flags_{0};
    std::atomic<bool> accept_flag_{false};
    std::atomic<uint8_t> have_sensor_data_{0};
    std::atomic<uint32_t> cycles_{0};
    std::atomic<uint32_t> bad_count_{0};
    std::atomic<byte> packet_state_;

    // Double-buffered state for ISR-safe communication (lock-free)
    // ISR writes to state_buffers_[isr_buffer_index_], main thread reads from the other buffer
    FineOffsetState state_buffers_[2]{};
    std::atomic<uint8_t> isr_buffer_index_{0};  // Which buffer ISR writes to (0 or 1)
    std::atomic<bool> has_pending_state_{false};

    // Fixed-size circular buffer for recent states (replaces std::deque)
    FineOffsetState states_[config::MAX_RECENT_STATES]{};
    uint8_t states_head_{0};
    uint8_t states_count_{0};

    // Fixed-size array for sensor states (replaces std::map) - 8-bit sensor IDs = max 256
    FineOffsetState sensor_states_[config::MAX_SENSOR_IDS]{};
    bool sensor_states_valid_[config::MAX_SENSOR_IDS]{};
    bool sensor_states_consumed_[config::MAX_SENSOR_IDS]{};  // Track if data has been read

    // Value semantics for last bad/unknown (replaces shared_ptr)
    FineOffsetState last_bad_{};
    bool has_last_bad_{false};
    bool last_bad_consumed_{true};  // Start as consumed

    // Unknown IDs already announced at INFO level (once per ID per boot, so a neighbor's sensor doesn't spam)
    // Never cleared: a formerly-configured ID that becomes unknown again won't be re-announced (anti-spam).
    std::bitset<config::MAX_SENSOR_IDS> announced_unknown_ids_{};

    // Reception tracking for staleness/drift (NOT cleared by periodic_cleanup, unlike the consumed-state data).
    // millis() of the last valid+plausible packet per ID; only meaningful where seen_ids_ is set.
    uint32_t last_seen_ms_[config::MAX_SENSOR_IDS]{};
    std::bitset<config::MAX_SENSOR_IDS> seen_ids_{};
    // Valid packets per ID since it (re)appeared, saturating; reset once it ages out of the heard list.
    uint8_t heard_count_[config::MAX_SENSOR_IDS]{};

    // Most recent unknown ID and how many consecutive valid packets it has sent. A WH2 sends each reading
    // twice, so count >= 2 filters out one-off noise that happens to pass the CRC.
    uint8_t latest_unknown_id_{0};
    uint8_t latest_unknown_count_{0};
    uint32_t latest_unknown_ms_{0};
};

#ifdef USE_FINEOFFSET_SENSOR
class FineOffsetSensor;
#endif
#ifdef USE_FINEOFFSET_TEXT_SENSOR
class FineOffsetTextSensor;
#endif

class FineOffsetComponent : public Component {
   public:
    FineOffsetComponent() : store_(this) {}

    void set_pin(InternalGPIOPin* pin) { pin_ = pin; }
    void setup() override;
    void loop() override;
    void dump_config() override;

    // Public API for sensors to pull data
    [[nodiscard]] std::optional<ConsumedStateGuard<FineOffsetState>> get_state_for_sensor_no(uint8_t sensor_no) {
        return this->store_.get_state_for_sensor_no(sensor_no);
    }

    // Register known sensor IDs for unknown sensor detection. Reference counted: one sensor config may hold
    // the same ID twice (configured == active), and IDs change at runtime (override/drift).
    void register_known_sensor(uint8_t sensor_no) {
        if (this->known_sensor_refs_[sensor_no] < UINT8_MAX)
            this->known_sensor_refs_[sensor_no]++;
    }
    void unregister_known_sensor(uint8_t sensor_no) {
        if (this->known_sensor_refs_[sensor_no] > 0)
            this->known_sensor_refs_[sensor_no]--;
    }

    [[nodiscard]] bool is_unknown_sensor(uint8_t sensor_no) const { return this->known_sensor_refs_[sensor_no] == 0; }

    /// Milliseconds since the last valid packet from `sensor_no`, or nullopt if never heard since boot.
    [[nodiscard]] std::optional<uint32_t> last_seen_age_ms(uint8_t sensor_no) const {
        if (!this->store_.seen_ids_.test(sensor_no))
            return std::nullopt;
        return millis() - this->store_.last_seen_ms_[sensor_no];  // unsigned math is millis()-wrap safe
    }

    struct UnknownCandidate {
        uint8_t sensor_id;
        uint8_t count;    // consecutive valid packets
        uint32_t age_ms;  // since the latest one
    };
    /// The most recently heard unknown sensor, if any (and if it is still unknown).
    [[nodiscard]] std::optional<UnknownCandidate> latest_unknown() const {
        const uint8_t id = this->store_.latest_unknown_id_;
        if (id == 0 || !this->is_unknown_sensor(id))
            return std::nullopt;
        return UnknownCandidate{id, this->store_.latest_unknown_count_, millis() - this->store_.latest_unknown_ms_};
    }

    /// Write the IDs heard recently, in numeric order, e.g. "23 (-18°C), 178*".
    /// `*` marks an ID claimed by a sensor config; others carry their latest temperature to identify them.
    /// An empty string means nothing qualifies. Entries that don't fit are replaced by "...".
    void format_heard_list(char* buf, size_t len);

#ifdef USE_FINEOFFSET_TEXT_SENSOR
    [[nodiscard]] std::optional<ConsumedStateGuard<FineOffsetState>> get_last_state(FineOffsetTextSensorType type) {
        return this->store_.get_last_state(type);
    }
#endif

   protected:
    friend class FineOffsetStore;
    FineOffsetStore store_;
    InternalGPIOPin* pin_;
    // Per-ID reference counts (256 bytes BSS, O(1), no heap)
    uint8_t known_sensor_refs_[config::MAX_SENSOR_IDS]{};

    void schedule_diagnostic_log();
};

}  // namespace fineoffset
}  // namespace esphome