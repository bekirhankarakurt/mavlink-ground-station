#include "mavgs/mission.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <sstream>

#include "mavgs/enums.hpp"

namespace mavgs {

namespace {

double parse_number(const std::string& token, int line, const char* what) {
  char* end = nullptr;
  const double value = std::strtod(token.c_str(), &end);
  if (token.empty() || *end != '\0' || !std::isfinite(value)) {
    throw MissionParseError(line, std::string("invalid ") + what + " '" + token + "'");
  }
  return value;
}

double parse_ranged(const std::string& token, int line, const char* what, double lo, double hi) {
  const double value = parse_number(token, line, what);
  if (value < lo || value > hi) {
    throw MissionParseError(line, std::string(what) + " " + token + " out of range [" +
                                      std::to_string(static_cast<int>(lo)) + ", " +
                                      std::to_string(static_cast<int>(hi)) + "]");
  }
  return value;
}

std::int32_t to_e7(double degrees) {
  return static_cast<std::int32_t>(std::llround(degrees * 1e7));
}

void expect_args(const std::vector<std::string>& t, std::size_t min, std::size_t max, int line,
                 const char* usage) {
  const std::size_t args = t.size() - 1;
  if (args < min || args > max) {
    throw MissionParseError(line, "usage: " + std::string(usage));
  }
}

bool close_enough(float a, float b) {
  constexpr float kTolerance = 0.01F;
  if (std::isnan(a) || std::isnan(b)) return std::isnan(a) && std::isnan(b);
  return a == b || std::fabs(a - b) <= kTolerance;
}

bool close_enough(std::int32_t a, std::int32_t b) {
  return std::llabs(static_cast<long long>(a) - static_cast<long long>(b)) <= 1;
}

/// Name of the first field that differs, or nullptr.
const char* differing_field(const MissionItem& a, const MissionItem& b) {
  if (a.command != b.command) return "command";
  if (a.frame != b.frame) return "frame";
  if (!close_enough(a.param1, b.param1)) return "param1";
  if (!close_enough(a.param2, b.param2)) return "param2";
  if (!close_enough(a.param3, b.param3)) return "param3";
  if (!close_enough(a.param4, b.param4)) return "param4";
  if (!close_enough(a.x, b.x)) return "latitude";
  if (!close_enough(a.y, b.y)) return "longitude";
  if (!close_enough(a.z, b.z)) return "altitude";
  return nullptr;
}

std::string format_position(const MissionItem& item) {
  std::ostringstream out;
  out << std::fixed << std::setprecision(7) << (item.x / 1e7) << ' ' << (item.y / 1e7);
  return out.str();
}

/// One line of the mission format, empty for an unknown command. Fields without
/// a place in the format are left out; the caller checks that none were needed.
std::string format_item(const MissionItem& item) {
  std::ostringstream out;
  out << std::setprecision(9);  // enough digits to restore any float
  switch (static_cast<MavCmd>(item.command)) {
    case MavCmd::NavTakeoff: out << "takeoff " << item.z; break;
    case MavCmd::NavWaypoint:
      out << "waypoint " << format_position(item) << ' ' << item.z;
      if (item.param1 != 0.0F) out << ' ' << item.param1;
      break;
    case MavCmd::NavLand:
      out << "land";
      if (item.x != 0 || item.y != 0) out << ' ' << format_position(item);
      break;
    case MavCmd::NavReturnToLaunch: out << "rtl"; break;
    default: break;
  }
  return out.str();
}

/// True if reading `line` back gives exactly `item`.
bool restores(const std::string& line, const MissionItem& item) {
  try {
    std::istringstream in(line);
    const auto parsed = parse_mission(in);
    return parsed.size() == 1 && parsed.front() == item;
  } catch (const MissionParseError&) {
    return false;
  }
}

}  // namespace

std::vector<MissionItem> parse_mission(std::istream& in) {
  std::vector<MissionItem> items;
  std::string text;
  int line = 0;
  while (std::getline(in, text)) {
    ++line;
    if (const auto hash = text.find('#'); hash != std::string::npos) text.resize(hash);
    std::istringstream words(text);
    std::vector<std::string> t;
    for (std::string w; words >> w;) t.push_back(w);
    if (t.empty()) continue;
    std::transform(t[0].begin(), t[0].end(), t[0].begin(),
                   [](unsigned char c) { return static_cast<char>(std::tolower(c)); });

    MissionItem item;
    item.frame = static_cast<std::uint8_t>(MavFrame::GlobalRelativeAltInt);
    if (t[0] == "takeoff") {
      expect_args(t, 1, 1, line, "takeoff <alt_m>");
      item.command = static_cast<std::uint16_t>(MavCmd::NavTakeoff);
      item.z = static_cast<float>(parse_ranged(t[1], line, "altitude", 1, 10000));
    } else if (t[0] == "waypoint") {
      expect_args(t, 3, 4, line, "waypoint <lat> <lon> <alt_m> [hold_s]");
      item.command = static_cast<std::uint16_t>(MavCmd::NavWaypoint);
      item.x = to_e7(parse_ranged(t[1], line, "latitude", -90, 90));
      item.y = to_e7(parse_ranged(t[2], line, "longitude", -180, 180));
      item.z = static_cast<float>(parse_ranged(t[3], line, "altitude", 1, 10000));
      if (t.size() == 5) {
        item.param1 = static_cast<float>(parse_ranged(t[4], line, "hold time", 0, 3600));
      }
    } else if (t[0] == "land") {
      if (t.size() != 1 && t.size() != 3) throw MissionParseError(line, "usage: land [<lat> <lon>]");
      item.command = static_cast<std::uint16_t>(MavCmd::NavLand);
      if (t.size() == 3) {
        item.x = to_e7(parse_ranged(t[1], line, "latitude", -90, 90));
        item.y = to_e7(parse_ranged(t[2], line, "longitude", -180, 180));
      }
    } else if (t[0] == "rtl") {
      expect_args(t, 0, 0, line, "rtl");
      item.command = static_cast<std::uint16_t>(MavCmd::NavReturnToLaunch);
      item.frame = static_cast<std::uint8_t>(MavFrame::Mission);
    } else {
      throw MissionParseError(line, "unknown command '" + t[0] + "'");
    }
    items.push_back(item);
    if (items.size() > kMaxMissionItems) {
      throw MissionParseError(line, "too many items (max " + std::to_string(kMaxMissionItems) + ")");
    }
  }
  if (items.empty()) throw MissionParseError(line, "mission has no items");
  return items;
}

std::vector<MissionItem> load_mission(const std::string& path) {
  std::ifstream in(path);
  if (!in) throw std::runtime_error("cannot open mission file: " + path);
  return parse_mission(in);
}

std::string format_mission(const std::vector<MissionItem>& items) {
  std::string text;
  for (std::size_t i = 0; i < items.size(); ++i) {
    const std::string line = format_item(items[i]);
    if (!restores(line, items[i])) {
      throw std::runtime_error("item " + std::to_string(i) + " (command " +
                               std::to_string(items[i].command) +
                               ") cannot be expressed in the mission file format");
    }
    text += line + '\n';
  }
  return text;
}

void save_mission(const std::string& path, const std::vector<MissionItem>& items) {
  const std::string text = format_mission(items);
  std::ofstream out(path);
  out << text;
  out.close();
  if (!out) throw std::runtime_error("cannot write mission file: " + path);
}

std::optional<std::string> mission_difference(const std::vector<MissionItem>& expected,
                                              const std::vector<MissionItem>& actual) {
  if (expected.size() != actual.size()) {
    return "expected " + std::to_string(expected.size()) + " items, vehicle has " +
           std::to_string(actual.size());
  }
  for (std::size_t i = 0; i < expected.size(); ++i) {
    if (const char* field = differing_field(expected[i], actual[i]); field != nullptr) {
      return "item " + std::to_string(i) + ": " + field + " differs";
    }
  }
  return std::nullopt;
}

MissionItem from_wire(const MissionItemInt& wire) {
  MissionItem item;
  item.command = wire.command;
  item.frame = wire.frame;
  item.param1 = wire.param1;
  item.param2 = wire.param2;
  item.param3 = wire.param3;
  item.param4 = wire.param4;
  item.x = wire.x;
  item.y = wire.y;
  item.z = wire.z;
  return item;
}

MissionItemInt to_wire(const MissionItem& item, std::uint16_t seq, std::uint8_t target_system,
                       std::uint8_t target_component) {
  MissionItemInt m;
  m.param1 = item.param1;
  m.param2 = item.param2;
  m.param3 = item.param3;
  m.param4 = item.param4;
  m.x = item.x;
  m.y = item.y;
  m.z = item.z;
  m.seq = seq;
  m.command = item.command;
  m.target_system = target_system;
  m.target_component = target_component;
  m.frame = item.frame;
  m.current = seq == 0 ? 1 : 0;
  m.autocontinue = 1;
  return m;
}

void MissionUploader::fail(std::string reason) {
  state_ = State::Failed;
  error_ = std::move(reason);
}

std::vector<Message> MissionUploader::start(std::vector<MissionItem> items, std::uint64_t now_us) {
  items_ = std::move(items);
  sent_ = 0;
  retries_ = 0;
  error_.clear();
  if (items_.empty() || items_.size() > kMaxMissionItems) {
    fail("mission must contain 1.." + std::to_string(kMaxMissionItems) + " items");
    return {};
  }
  state_ = State::Uploading;
  last_tx_us_ = now_us;
  last_tx_ = MissionCount{static_cast<std::uint16_t>(items_.size()), target_system_, target_component_};
  return {last_tx_};
}

std::vector<Message> MissionUploader::on_message(const Message& message, std::uint64_t now_us) {
  if (state_ != State::Uploading) return {};

  if (const auto* request = std::get_if<MissionRequestInt>(&message)) {
    if (request->seq >= items_.size()) {
      fail("vehicle requested item " + std::to_string(request->seq) + " of " +
           std::to_string(items_.size()));
      return {};
    }
    if (request->seq == sent_) ++sent_;
    retries_ = 0;
    last_tx_us_ = now_us;
    last_tx_ = to_wire(items_[request->seq], request->seq, target_system_, target_component_);
    return {last_tx_};
  }
  if (const auto* ack = std::get_if<MissionAck>(&message)) {
    if (ack->type == static_cast<std::uint8_t>(MissionResult::Accepted)) {
      // The vehicle accepts after the final item, so an earlier ACK is a late duplicate.
      if (sent_ == items_.size()) state_ = State::Done;
    } else {
      fail("vehicle rejected mission (result " + std::to_string(ack->type) + ")");
    }
  }
  return {};
}

std::vector<Message> MissionUploader::poll(std::uint64_t now_us) {
  if (state_ != State::Uploading || now_us - last_tx_us_ < kRetryUs) return {};
  if (retries_ >= kMaxRetries) {
    fail("upload timed out");
    return {};
  }
  ++retries_;
  last_tx_us_ = now_us;
  return {last_tx_};
}

void MissionDownloader::fail(std::string reason) {
  state_ = State::Failed;
  error_ = std::move(reason);
}

std::vector<Message> MissionDownloader::request(const Message& message, std::uint64_t now_us) {
  retries_ = 0;
  last_tx_us_ = now_us;
  last_tx_ = message;
  return {last_tx_};
}

std::vector<Message> MissionDownloader::request_next(std::uint64_t now_us) {
  return request(MissionRequestInt{static_cast<std::uint16_t>(items_.size()), target_system_, target_component_},
                 now_us);
}

Message MissionDownloader::ack(MissionResult result) const {
  return MissionAck{target_system_, target_component_, static_cast<std::uint8_t>(result)};
}

std::vector<Message> MissionDownloader::start(std::uint64_t now_us) {
  items_.clear();
  total_ = 0;
  error_.clear();
  state_ = State::Counting;
  return request(MissionRequestList{target_system_, target_component_}, now_us);
}

std::vector<Message> MissionDownloader::on_count(const MissionCount& count, std::uint64_t now_us) {
  if (state_ == State::Receiving) {
    // A repeated count is the answer to a retried request; a new one means the mission was replaced.
    if (count.count != total_) fail("mission changed during download");
    return {};
  }
  if (count.count > kMaxMissionItems) {
    fail("vehicle reports " + std::to_string(count.count) + " items (max " +
         std::to_string(kMaxMissionItems) + ")");
    return {ack(MissionResult::NoSpace)};
  }
  total_ = count.count;
  if (total_ == 0) {
    state_ = State::Done;
    return {ack(MissionResult::Accepted)};
  }
  state_ = State::Receiving;
  return request_next(now_us);
}

std::vector<Message> MissionDownloader::on_item(const MissionItemInt& item, std::uint64_t now_us) {
  if (state_ != State::Receiving || item.seq != items_.size()) return {};
  items_.push_back(from_wire(item));
  if (items_.size() < total_) return request_next(now_us);
  state_ = State::Done;
  return {ack(MissionResult::Accepted)};
}

std::vector<Message> MissionDownloader::on_message(const Message& message, std::uint64_t now_us) {
  if (!active()) return {};
  if (const auto* count = std::get_if<MissionCount>(&message)) return on_count(*count, now_us);
  if (const auto* item = std::get_if<MissionItemInt>(&message)) return on_item(*item, now_us);
  if (const auto* result = std::get_if<MissionAck>(&message)) {
    // The vehicle only acknowledges a download to refuse it; a stray success is not for us.
    if (result->type != static_cast<std::uint8_t>(MissionResult::Accepted)) {
      fail("vehicle refused download (result " + std::to_string(result->type) + ")");
    }
  }
  return {};
}

std::vector<Message> MissionDownloader::poll(std::uint64_t now_us) {
  if (!active() || now_us - last_tx_us_ < kRetryUs) return {};
  if (retries_ >= kMaxRetries) {
    fail("download timed out after " + std::to_string(items_.size()) + " items");
    return {};
  }
  ++retries_;
  last_tx_us_ = now_us;
  return {last_tx_};
}

}  // namespace mavgs
