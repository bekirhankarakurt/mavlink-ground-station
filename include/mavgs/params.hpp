#pragma once

#include <cstdint>
#include <iosfwd>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include "mavgs/enums.hpp"
#include "mavgs/messages.hpp"

namespace mavgs {

inline constexpr std::size_t kParamIdMax = 16;
inline constexpr std::size_t kMaxParams = 4096;

/// MAV_PARAM_TYPE values used on the wire.
enum class MavParamType : std::uint8_t {
  Uint8 = 1,
  Int8 = 2,
  Uint16 = 3,
  Int16 = 4,
  Uint32 = 5,
  Int32 = 6,
  Uint64 = 7,
  Int64 = 8,
  Real32 = 9,
  Real64 = 10
};

/// How integer parameter values occupy the PARAM_VALUE / PARAM_SET float field.
enum class ParamEncoding : std::uint8_t { Bytewise, Cast };

/// PX4 uses a bytewise union; ArduPilot casts to float; anything else is bytewise.
[[nodiscard]] ParamEncoding encoding_for_autopilot(std::uint8_t autopilot);

[[nodiscard]] bool is_supported_param_type(std::uint8_t type);
[[nodiscard]] bool is_integer_param_type(MavParamType type);
[[nodiscard]] const char* param_type_name(MavParamType type);

/// One vehicle parameter after the wire float has been decoded.
struct Param {
  std::uint8_t system = 0;
  std::uint8_t component = 0;
  std::string name;
  MavParamType type = MavParamType::Real32;
  double value = 0;
};

[[nodiscard]] inline bool operator==(const Param& a, const Param& b) {
  return a.system == b.system && a.component == b.component && a.name == b.name && a.type == b.type &&
         a.value == b.value;
}

class ParamParseError : public std::runtime_error {
 public:
  ParamParseError(int line, const std::string& what)
      : std::runtime_error("line " + std::to_string(line) + ": " + what), line_(line) {}
  [[nodiscard]] int line() const { return line_; }

 private:
  int line_;
};

/// Encodes `value` into the PARAM float field. Throws std::invalid_argument if
/// the value does not fit `type` or would not round-trip under `encoding`.
[[nodiscard]] float encode_param_value(double value, MavParamType type, ParamEncoding encoding);

/// Decodes a PARAM float field. Throws std::invalid_argument for unsupported types
/// or a non-finite REAL32.
[[nodiscard]] double decode_param_value(float wire, MavParamType type, ParamEncoding encoding);

/// True if `value` can be stored as `type` without rounding.
[[nodiscard]] bool param_value_fits_type(double value, MavParamType type);

/// True if `value` fits `type` and, for Cast encoding, survives the float field
/// without rounding.
[[nodiscard]] bool param_value_fits(double value, MavParamType type, ParamEncoding encoding);

[[nodiscard]] std::string format_param_value(const Param& param);

/// Parses a QGroundControl .params file (tab-separated, # comments).
/// Throws ParamParseError with the offending line.
[[nodiscard]] std::vector<Param> parse_params(std::istream& in);
[[nodiscard]] std::vector<Param> load_params(const std::string& path);

/// Writes parameters in the parse_params() format.
[[nodiscard]] std::string format_params(const std::vector<Param>& params);
void save_params(const std::string& path, const std::vector<Param>& params);

/// Lists every difference between a file and the vehicle. Empty if they match.
/// Names present on only one side are reported; nothing is skipped.
[[nodiscard]] std::vector<std::string> params_difference(const std::vector<Param>& file,
                                                         const std::vector<Param>& vehicle);

/// Checks a loaded file against the vehicle list. Unknown names, type mismatches
/// and values that do not fit are errors. Does not write anything.
[[nodiscard]] std::optional<std::string> validate_param_load(const std::vector<Param>& file,
                                                             const std::vector<Param>& vehicle,
                                                             ParamEncoding encoding);

/// Parameters from `file` whose values differ from `vehicle`. Call only after
/// validate_param_load() succeeds.
[[nodiscard]] std::vector<Param> params_to_set(const std::vector<Param>& file,
                                               const std::vector<Param>& vehicle);

[[nodiscard]] const Param* find_param(const std::vector<Param>& params, const std::string& name);

/// Client side of the MAVLink parameter protocol: full list download, single
/// read and confirmed set. Lost, duplicated and out-of-order PARAM_VALUE
/// messages are recovered by re-requesting missing indices. Pure state machine.
class ParamManager {
 public:
  enum class State : std::uint8_t { Idle, Listing, Fetching, Reading, Setting, Done, Failed };

  static constexpr std::uint64_t kRetryUs = 1'000'000;
  static constexpr int kMaxRetries = 5;

  ParamManager(std::uint8_t target_system, std::uint8_t target_component)
      : target_system_(target_system), target_component_(target_component) {}

  void set_target(std::uint8_t system, std::uint8_t component) {
    target_system_ = system;
    target_component_ = component;
  }
  void set_encoding(ParamEncoding encoding) { encoding_ = encoding; }
  [[nodiscard]] ParamEncoding encoding() const { return encoding_; }

  [[nodiscard]] std::vector<Message> start_list(std::uint64_t now_us);
  [[nodiscard]] std::vector<Message> start_read(std::string name, std::uint64_t now_us);
  /// Sets `name` to `value`. If the type is not yet known, reads the parameter first.
  [[nodiscard]] std::vector<Message> start_set(std::string name, double value, std::uint64_t now_us);
  [[nodiscard]] std::vector<Message> on_message(const Message& message, std::uint64_t now_us);
  [[nodiscard]] std::vector<Message> poll(std::uint64_t now_us);

  [[nodiscard]] State state() const { return state_; }
  [[nodiscard]] bool active() const {
    return state_ == State::Listing || state_ == State::Fetching || state_ == State::Reading ||
           state_ == State::Setting;
  }
  [[nodiscard]] const std::string& error() const { return error_; }
  [[nodiscard]] const std::vector<Param>& params() const { return params_; }
  [[nodiscard]] const Param& result() const { return result_; }
  [[nodiscard]] std::size_t total() const { return total_; }
  [[nodiscard]] std::size_t received() const { return received_; }

 private:
  void fail(std::string reason);
  void reset_transfer();
  [[nodiscard]] std::vector<Message> request(const Message& message, std::uint64_t now_us);
  [[nodiscard]] Message request_list() const;
  [[nodiscard]] Message request_read_index(std::uint16_t index) const;
  [[nodiscard]] Message request_read_name(const std::string& name) const;
  [[nodiscard]] Message make_set(const Param& param) const;
  [[nodiscard]] bool decode_value(const ParamValue& wire, Param& out);
  [[nodiscard]] std::optional<std::uint16_t> first_missing() const;
  void store_listed(const Param& param, std::uint16_t index, std::uint16_t count);
  [[nodiscard]] std::vector<Message> on_listed_value(const ParamValue& value, std::uint64_t now_us);
  [[nodiscard]] std::vector<Message> on_read_value(const ParamValue& value, std::uint64_t now_us);
  [[nodiscard]] std::vector<Message> on_set_value(const ParamValue& value, std::uint64_t now_us);
  [[nodiscard]] std::vector<Message> begin_set(std::uint64_t now_us);
  void remember(const Param& param);

  std::uint8_t target_system_;
  std::uint8_t target_component_;
  ParamEncoding encoding_ = ParamEncoding::Bytewise;
  State state_ = State::Idle;
  std::string error_;
  std::vector<Param> params_;
  std::vector<std::uint8_t> have_;  ///< 1 if that list index has been stored
  Param result_;
  std::string pending_name_;
  std::string mismatch_;  ///< Last non-matching echo of the current set.
  double pending_value_ = 0;
  MavParamType pending_type_ = MavParamType::Real32;
  bool set_after_read_ = false;
  std::size_t total_ = 0;
  std::size_t received_ = 0;
  std::uint64_t last_tx_us_ = 0;
  int retries_ = 0;
  Message last_tx_;
};

}  // namespace mavgs
