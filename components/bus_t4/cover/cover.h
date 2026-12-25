#pragma once

#include "esphome/components/cover/cover.h"
#include "esphome/core/preferences.h"
#include "../bus_t4.h"
#include <string>

namespace esphome::bus_t4 {

// Position update interval during movement (ms)
static constexpr uint32_t POSITION_UPDATE_INTERVAL = 500;

// Position threshold below which cover is considered fully closed
static constexpr float CLOSED_POSITION_THRESHOLD = 0.007f;

// Minimum valid learned duration (ms) - ignore if shorter
static constexpr uint32_t MIN_LEARNED_DURATION = 3000;  // 3 seconds

// Maximum valid learned duration (ms) - ignore if longer
static constexpr uint32_t MAX_LEARNED_DURATION = 300000;  // 5 minutes

// Deviation threshold for updating learned values (10%)
static constexpr float LEARNING_DEVIATION_THRESHOLD = 0.10f;

// Discovery rounds to wait for a device type 0x04 answer before trusting the address
static constexpr uint8_t DISCOVERY_TYPE_ATTEMPTS = 3;

// Reported by controllers for a position they do not know
static constexpr uint16_t POSITION_UNKNOWN = 0xFFFF;

// Structure for persisting learned durations
struct LearnedDurations {
  uint32_t open_duration;
  uint32_t close_duration;
  bool valid;  // Set to true after first successful learning
};

// Known product identifiers for device-specific handling
// Products starting with WLA = Walky (uses 1-byte position)
static const std::string PRODUCT_WALKY = "WLA";
// Products starting with ROB = Robus family (no position query during movement)
static const std::string PRODUCT_ROBUS = "ROB";

class BusT4Cover : public cover::Cover, public BusT4Device, public Component {
 public:
  BusT4Cover() = default;

  cover::CoverTraits get_traits() override;

  void setup() override;
  void loop() override;
  void dump_config() override;

  // Called when a packet is received from the bus
  void on_packet(const T4Packet &packet) override;

  // Configuration setters (from YAML)
  void set_open_duration(uint32_t duration) { open_duration_ = duration; }
  void set_close_duration(uint32_t duration) { close_duration_ = duration; }
  void set_auto_learn_timing(bool enable) { auto_learn_timing_ = enable; }
  void set_position_report_interval(uint32_t interval) { position_report_interval_ = interval; }
  void set_force_estimated_position(bool enable) { force_estimated_position_ = enable; }

  // Pin the control unit address and skip discovery
  void set_controller_address(uint16_t address) {
    target_address_.address = static_cast<uint8_t>(address >> 8);
    target_address_.endpoint = static_cast<uint8_t>(address & 0xFF);
    address_pinned_ = true;
  }

  // Re-run bus discovery and device identification
  void rediscover();

  // Motor controller configuration (runtime)
  // These send commands to the motor controller to change its settings
  void set_auto_close(bool enable);      // L1 - Auto-close after opening
  void set_photo_close(bool enable);     // L2 - Close after photo sensor clears
  void set_always_close(bool enable);    // L3 - Always close (ignore hold-open)
  void set_standby(bool enable);         // Standby mode (power saving)
  void set_peak_mode(bool enable);       // Peak (extra torque at the start of a movement)
  void set_pre_flash(bool enable);       // Pre-flash warning light

  // Raw command for debugging/testing
  // Accepts hex string like "55.0C.00.FF..." or "550C00FF..."
  void send_raw_cmd(const std::string &data);

 protected:
  void control(const cover::CoverCall &call) override;

 private:
  // Parse different packet types
  void parse_dep_packet(const T4Packet &packet);
  void parse_dmp_packet(const T4Packet &packet);
  void parse_oxi_packet(const T4Packet &packet);  // OXI receiver (remote control)

  // Request current position from controller
  void request_position();

  // Request status from controller
  void request_status();

  // Update position from encoder value
  void update_position(uint16_t encoder_pos);

  // Decode a position payload, whose width varies by controller
  bool read_position_value(const T4Packet &packet, uint16_t *out, bool walky_one_byte = true) const;

  // Latch the control unit address found by discovery
  void accept_controller(T4Source addr, const char *via);

  // Adopt the current encoder reading as the open position
  void learn_open_position();

  // Publish state only if changed
  void publish_state_if_changed();

  // Device initialization
  void init_device();
  void init_oxi_device();  // Initialize OXI receiver (if present)
  bool init_ok_{false};
  uint8_t init_step_{0};  // Initialization state machine step
  uint8_t discovery_attempts_{0};  // Discovery retry counter for exponential backoff
  bool controller_found_{false};   // Control unit latched - ignore later responders
  bool address_pinned_{false};     // Control unit address came from YAML
  uint32_t get_discovery_interval() const;  // Get current discovery retry interval

  // Device identification - for device-specific handling
  std::string product_name_;           // Product name (e.g., "WLA1", "ROBUSHSR10")
  std::string manufacturer_;           // Manufacturer name
  std::string firmware_version_;       // Firmware version string
  bool is_walky_{false};               // Walky gates: 1-byte position values
  bool is_robus_{false};               // Robus gates: no position query during movement

  // OXI receiver tracking
  T4Source oxi_address_{0x00, 0x00};   // OXI receiver address (if present)
  bool has_oxi_{false};                // Whether OXI receiver was found
  std::string oxi_product_;            // OXI product name
  std::string oxi_firmware_;           // OXI firmware version

  // Position tracking
  uint16_t pos_max_{2048};       // Encoder position for fully open
  uint16_t pos_min_{0};          // Encoder position for fully closed
  uint16_t pos_current_{0};      // Current encoder position
  uint16_t encoder_max_{0};      // Physical encoder limit (INF_MAX_OPN), not the open point
  bool pos_max_from_cu_{false};  // pos_max_ came from INF_POS_MAX rather than a fallback
  bool pos_max_learned_{false};  // pos_max_ was taken from the encoder at full open

  // Motor type
  T4MotorType motor_type_{MOTOR_SLIDING};

  // Target position for time-based positioning
  float target_position_{-1.0f};
  cover::CoverOperation target_op_{cover::COVER_OPERATION_IDLE};  // Direction that reaches the target
  bool target_moving_{false};       // The gate has moved toward the target since it was set

  // Time-based position tracking (for gates without encoder feedback)
  // Configure open_duration and close_duration in seconds
  uint32_t open_duration_{20000};   // Time to fully open (ms) - default 20s
  uint32_t close_duration_{20000};  // Time to fully close (ms) - default 20s
  uint32_t movement_start_time_{0}; // When current movement started
  uint32_t moving_since_{0};        // When the cover left idle, whichever path moved it
  cover::CoverOperation moving_op_{cover::COVER_OPERATION_IDLE};  // Direction moving_since_ belongs to
  bool overdue_check_{false};       // The next status answer is for an overdue movement
  float position_at_start_{0.0f};   // Position when movement started

  // Auto-learning for open/close durations
  bool auto_learn_timing_{true};         // Whether to auto-learn timing
  bool learning_open_{false};            // Currently learning open duration
  bool learning_close_{false};           // Currently learning close duration
  uint32_t learning_start_time_{0};      // When learning movement started
  bool end_confirmed_{false};            // Position is an end the controller reported, not an estimate
  ESPPreferenceObject pref_;             // Preference storage for learned values

  // Timing
  uint32_t last_position_update_{0};
  uint32_t last_position_publish_{0};  // Rate-limit position publishing
  uint32_t position_report_interval_{1000};  // Position report rate (ms)
  uint32_t last_init_attempt_{0};
  uint32_t last_status_refresh_{0};  // Periodic status refresh

  // Position source tracking
  bool force_estimated_position_{false};  // Ignore encoder reports, always estimate from timing
  bool has_encoder_{false};          // True if device reports encoder positions
  uint32_t last_encoder_update_{0};  // Last time we got encoder data

  // State tracking for change detection
  cover::CoverOperation last_published_op_{cover::COVER_OPERATION_IDLE};
  float last_published_pos_{-1.0f};

  // Helper methods for learning
  void set_confirmed_end(float position) {
    this->position = position;
    end_confirmed_ = true;
  }
  void start_learning_open();
  void start_learning_close();
  void finish_learning_open();
  void finish_learning_close();
  void cancel_learning();
  void save_learned_durations();
  void load_learned_durations();

  // Info queries the controller refused, for dump_config
  static constexpr uint8_t MAX_REFUSED = 8;
  struct RefusedQuery {
    uint8_t command;
    uint8_t status;
  };
  RefusedQuery refused_[MAX_REFUSED]{};
  uint8_t refused_count_{0};
  void note_refused_query(uint8_t command, uint8_t status);
  static const char *info_command_name(uint8_t command);

  // Stops at the target, or drops it once the gate moves the other way
  void check_target();

  // Longer than any real movement: the state is stale
  bool movement_overdue(uint32_t now) const;

  // Request status confirmation after unexpected stop
  void request_status_confirmation();
  bool awaiting_confirmation_{false};
  cover::CoverOperation last_operation_{cover::COVER_OPERATION_IDLE};
};

} // namespace esphome::bus_t4
