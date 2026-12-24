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

/// A mission item in the form it is uploaded (MISSION_ITEM_INT without addressing).
struct MissionItem {
  std::uint16_t command = 0;
  std::uint8_t frame = 0;
  float param1 = 0, param2 = 0, param3 = 0, param4 = 0;
  std::int32_t x = 0, y = 0;  ///< degE7
  float z = 0;                ///< m, relative to home
};

class MissionParseError : public std::runtime_error {
 public:
  MissionParseError(int line, const std::string& what)
      : std::runtime_error("line " + std::to_string(line) + ": " + what), line_(line) {}
  [[nodiscard]] int line() const { return line_; }

 private:
  int line_;
};

[[nodiscard]] inline bool operator==(const MissionItem& a, const MissionItem& b) {
  return a.command == b.command && a.frame == b.frame && a.param1 == b.param1 &&
         a.param2 == b.param2 && a.param3 == b.param3 && a.param4 == b.param4 && a.x == b.x &&
         a.y == b.y && a.z == b.z;
}

inline constexpr std::size_t kMaxMissionItems = 700;

/// Parses the plain-text mission format:
///
/// @code
/// takeoff <alt_m>
/// waypoint <lat> <lon> <alt_m> [hold_s]
/// land [<lat> <lon>]
/// rtl
/// @endcode
///
/// '#' starts a comment. Throws MissionParseError with the offending line.
[[nodiscard]] std::vector<MissionItem> parse_mission(std::istream& in);
[[nodiscard]] std::vector<MissionItem> load_mission(const std::string& path);

/// Writes items in the parse_mission() format. Throws std::runtime_error naming
/// the first item the format cannot express, so nothing is dropped silently.
[[nodiscard]] std::string format_mission(const std::vector<MissionItem>& items);
/// format_mission() to a file, which is left untouched if formatting fails.
void save_mission(const std::string& path, const std::vector<MissionItem>& items);

/// Describes the first difference between two missions; nullopt if they match.
/// Allows for the rounding of a vehicle that stores items in its own units:
/// 1e-7 degrees in coordinates and 0.01 in altitudes and parameters.
[[nodiscard]] std::optional<std::string> mission_difference(const std::vector<MissionItem>& expected,
                                                            const std::vector<MissionItem>& actual);

/// Client side of the MAVLink mission upload protocol
/// (COUNT -> REQUEST_INT -> ITEM_INT ... -> ACK) with retry on timeout.
/// An accepting ACK counts only once every item was requested and sent; earlier it
/// can only be left over from a previous upload. A refusing ACK counts at any time.
/// Pure state machine: it returns messages to send and never touches I/O.
class MissionUploader {
 public:
  enum class State : std::uint8_t { Idle, Uploading, Done, Failed };

  static constexpr std::uint64_t kRetryUs = 1'000'000;
  static constexpr int kMaxRetries = 5;

  MissionUploader(std::uint8_t target_system, std::uint8_t target_component)
      : target_system_(target_system), target_component_(target_component) {}

  void set_target(std::uint8_t system, std::uint8_t component) {
    target_system_ = system;
    target_component_ = component;
  }

  [[nodiscard]] std::vector<Message> start(std::vector<MissionItem> items, std::uint64_t now_us);
  [[nodiscard]] std::vector<Message> on_message(const Message& message, std::uint64_t now_us);
  [[nodiscard]] std::vector<Message> poll(std::uint64_t now_us);

  [[nodiscard]] State state() const { return state_; }
  [[nodiscard]] const std::string& error() const { return error_; }
  [[nodiscard]] std::size_t total() const { return items_.size(); }
  /// Items requested in sequence and sent so far; a repeated or skipping request does not count.
  [[nodiscard]] std::size_t sent() const { return sent_; }

 private:
  void fail(std::string reason);

  std::uint8_t target_system_;
  std::uint8_t target_component_;
  State state_ = State::Idle;
  std::string error_;
  std::vector<MissionItem> items_;
  std::size_t sent_ = 0;
  std::uint64_t last_tx_us_ = 0;
  int retries_ = 0;
  Message last_tx_;
};

/// Client side of the MAVLink mission download protocol
/// (REQUEST_LIST -> COUNT, REQUEST_INT -> ITEM_INT ..., ACK) with retry on timeout.
/// Items are requested one at a time; anything but the requested item is a
/// duplicate or out of order and is dropped. Pure state machine, like MissionUploader.
class MissionDownloader {
 public:
  enum class State : std::uint8_t { Idle, Counting, Receiving, Done, Failed };

  static constexpr std::uint64_t kRetryUs = 1'000'000;
  static constexpr int kMaxRetries = 5;  ///< per request, not per mission

  MissionDownloader(std::uint8_t target_system, std::uint8_t target_component)
      : target_system_(target_system), target_component_(target_component) {}

  void set_target(std::uint8_t system, std::uint8_t component) {
    target_system_ = system;
    target_component_ = component;
  }

  [[nodiscard]] std::vector<Message> start(std::uint64_t now_us);
  [[nodiscard]] std::vector<Message> on_message(const Message& message, std::uint64_t now_us);
  [[nodiscard]] std::vector<Message> poll(std::uint64_t now_us);

  [[nodiscard]] State state() const { return state_; }
  [[nodiscard]] bool active() const { return state_ == State::Counting || state_ == State::Receiving; }
  [[nodiscard]] const std::string& error() const { return error_; }
  /// The items received so far; the complete mission once the state is Done.
  [[nodiscard]] const std::vector<MissionItem>& items() const { return items_; }
  [[nodiscard]] std::size_t total() const { return total_; }

 private:
  void fail(std::string reason);
  [[nodiscard]] std::vector<Message> request(const Message& message, std::uint64_t now_us);
  [[nodiscard]] std::vector<Message> request_next(std::uint64_t now_us);
  [[nodiscard]] Message ack(MissionResult result) const;
  [[nodiscard]] std::vector<Message> on_count(const MissionCount& count, std::uint64_t now_us);
  [[nodiscard]] std::vector<Message> on_item(const MissionItemInt& item, std::uint64_t now_us);

  std::uint8_t target_system_;
  std::uint8_t target_component_;
  State state_ = State::Idle;
  std::string error_;
  std::vector<MissionItem> items_;
  std::size_t total_ = 0;
  std::uint64_t last_tx_us_ = 0;
  int retries_ = 0;
  Message last_tx_;
};

[[nodiscard]] MissionItem from_wire(const MissionItemInt& wire);
[[nodiscard]] MissionItemInt to_wire(const MissionItem& item, std::uint16_t seq,
                                     std::uint8_t target_system, std::uint8_t target_component);

}  // namespace mavgs
