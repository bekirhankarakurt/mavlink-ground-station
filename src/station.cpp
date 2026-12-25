#include "mavgs/station.hpp"

#include <cmath>
#include <limits>

#include "mavgs/clock.hpp"
#include "mavgs/enums.hpp"

namespace mavgs {

namespace {

constexpr float kNaN = std::numeric_limits<float>::quiet_NaN();
constexpr int kMaxDatagramsPerService = 256;

const char* result_name(std::uint8_t result) {
  switch (static_cast<MavResult>(result)) {
    case MavResult::Accepted: return "ACCEPTED";
    case MavResult::TemporarilyRejected: return "TEMPORARILY_REJECTED";
    case MavResult::Denied: return "DENIED";
    case MavResult::Unsupported: return "UNSUPPORTED";
    case MavResult::Failed: return "FAILED";
    case MavResult::InProgress: return "IN_PROGRESS";
    case MavResult::Cancelled: return "CANCELLED";
  }
  return "UNKNOWN";
}

const char* command_name(std::uint16_t command) {
  switch (static_cast<MavCmd>(command)) {
    case MavCmd::NavReturnToLaunch: return "RTL";
    case MavCmd::NavLand: return "LAND";
    case MavCmd::NavTakeoff: return "TAKEOFF";
    case MavCmd::MissionStart: return "MISSION_START";
    case MavCmd::ComponentArmDisarm: return "ARM/DISARM";
    default: return "COMMAND";
  }
}

}  // namespace

Station::Station(Link& link, StationConfig config, TlogWriter* recorder)
    : link_(link),
      config_(config),
      recorder_(recorder),
      packer_(config.sysid, config.compid),
      uploader_(config.vehicle_sysid.value_or(1), 1),
      downloader_(config.vehicle_sysid.value_or(1), 1),
      params_(config.vehicle_sysid.value_or(1), 1),
      tracked_sysid_(config.vehicle_sysid) {
  apply_param_encoding();
}

void Station::log(std::string text) {
  events_.push_back({next_event_id_++, now_us_, std::move(text)});
  if (events_.size() > kMaxEvents) events_.pop_front();
}

bool Station::send(const Message& message) { return link_.send(packer_.pack(message)); }

bool Station::vehicle_online() const {
  return vehicle_.seen && now_us_ - vehicle_.last_heartbeat_us < kLinkTimeoutUs;
}

ParamEncoding Station::param_encoding() const {
  if (config_.param_encoding) return *config_.param_encoding;
  return encoding_for_autopilot(vehicle_.autopilot);
}

void Station::apply_param_encoding() { params_.set_encoding(param_encoding()); }

void Station::service(std::uint64_t now_us, std::chrono::milliseconds wait) {
  now_us_ = now_us;
  const auto entered = std::chrono::steady_clock::now();
  // Time spent blocked in `wait` counts, so timestamps and latency samples stay accurate.
  const auto advance_clock = [&] {
    if (wait.count() > 0) {
      const auto blocked = std::chrono::steady_clock::now() - entered;
      now_us_ = now_us + static_cast<std::uint64_t>(
                             std::chrono::duration_cast<std::chrono::microseconds>(blocked).count());
    }
  };

  Bytes datagram;
  auto timeout = wait;
  for (int i = 0; i < kMaxDatagramsPerService && link_.receive(datagram, timeout); ++i) {
    timeout = std::chrono::milliseconds(0);
    advance_clock();
    ingest(datagram);
  }
  advance_clock();
  periodic();
}

void Station::ingest(const Bytes& datagram) {
  for (const auto& parsed : parser_.feed(datagram)) {
    const Frame& frame = parsed.frame;
    if (frame.sysid == config_.sysid) continue;  // echo of another GCS with our id

    stats_.on_frame(frame.sysid, frame.compid, frame.seq, parsed.raw.size());
    if (recorder_ != nullptr) recorder_->append(wall_us(), parsed.raw);

    const auto message = decode(frame);
    if (message) handle(frame, *message);
  }
  stats_.on_crc_errors(parser_.stats().crc_errors);
}

void Station::handle(const Frame& frame, const Message& message) {
  if (const auto* hb = std::get_if<Heartbeat>(&message)) {
    const bool is_autopilot = hb->type != static_cast<std::uint8_t>(MavType::Gcs) &&
                              hb->autopilot != static_cast<std::uint8_t>(MavAutopilot::Invalid);
    if (!tracked_sysid_ && is_autopilot) {
      tracked_sysid_ = frame.sysid;
      log("vehicle detected: system " + std::to_string(frame.sysid));
    }
    if (tracked_sysid_ && frame.sysid == *tracked_sysid_ && is_autopilot) {
      const bool first = !vehicle_.seen;
      vehicle_.sysid = frame.sysid;
      vehicle_.compid = frame.compid;
      uploader_.set_target(frame.sysid, frame.compid);
      downloader_.set_target(frame.sysid, frame.compid);
      params_.set_target(frame.sysid, frame.compid);
      apply_param_encoding();
      if (first) was_online_ = true;
      const bool was_armed = vehicle_.armed();
      vehicle_.apply(message, now_us_);
      if (!first && was_armed != vehicle_.armed()) log(vehicle_.armed() ? "vehicle armed" : "vehicle disarmed");
    }
    return;
  }

  if (!tracked_sysid_ || frame.sysid != *tracked_sysid_) return;

  if (const auto* ack = std::get_if<CommandAck>(&message)) {
    if (command_status_ == CommandStatus::Pending && ack->command == pending_command_.command) {
      const bool ok = ack->result == static_cast<std::uint8_t>(MavResult::Accepted) ||
                      ack->result == static_cast<std::uint8_t>(MavResult::InProgress);
      command_status_ = ok ? CommandStatus::Accepted : CommandStatus::Rejected;
    }
    log(std::string(command_name(ack->command)) + ": " + result_name(ack->result));
  } else if (const auto* text = std::get_if<StatusText>(&message)) {
    log("vehicle: " + text->text);
  } else if (const auto* ping = std::get_if<Ping>(&message)) {
    if (ping->target_system == config_.sysid && ping->seq < ping_seq_ && !link_.is_replay() &&
        now_us_ >= ping->time_usec) {
      stats_.on_latency_sample(now_us_ - ping->time_usec);
    }
  } else if (is_download_reply(frame, message)) {
    relay_downloader(downloader_.on_message(message, now_us_));
  } else if (is_upload_reply(frame, message)) {
    relay_uploader(uploader_.on_message(message, now_us_));
  } else if (is_param_reply(frame, message)) {
    relay_params(params_.on_message(message, now_us_));
  } else {
    vehicle_.apply(message, now_us_);
  }
}

void Station::relay_uploader(const std::vector<Message>& messages) {
  for (const auto& m : messages) (void)send(m);
  const auto state = uploader_.state();
  if (state == last_upload_state_) return;
  last_upload_state_ = state;
  if (state == MissionUploader::State::Done) {
    mission_size_ = uploader_.total();
    log("mission uploaded: " + std::to_string(uploader_.total()) + " items");
  } else if (state == MissionUploader::State::Failed) {
    log("mission upload failed: " + uploader_.error());
  }
}

void Station::relay_downloader(const std::vector<Message>& messages) {
  for (const auto& m : messages) (void)send(m);
  const auto state = downloader_.state();
  if (state == last_download_state_) return;
  last_download_state_ = state;
  if (state == MissionDownloader::State::Done) {
    mission_size_ = downloader_.total();
    log("mission downloaded: " + std::to_string(downloader_.total()) + " items");
  } else if (state == MissionDownloader::State::Failed) {
    log("mission download failed: " + downloader_.error());
  }
}

void Station::relay_params(const std::vector<Message>& messages) {
  for (const auto& m : messages) (void)send(m);
  const auto state = params_.state();
  if (state == last_param_state_) return;
  last_param_state_ = state;
  if (state == ParamManager::State::Done) {
    if (!params_.params().empty() && params_.result().name.empty()) {
      log("parameters downloaded: " + std::to_string(params_.params().size()));
    } else if (!params_.result().name.empty()) {
      log("parameter " + params_.result().name + " = " + format_param_value(params_.result()));
    } else {
      log("parameters downloaded: 0");
    }
  } else if (state == ParamManager::State::Failed) {
    log("parameter transfer failed: " + params_.error());
  }
}

template <typename M>
bool Station::is_mission_reply(const Frame& frame, const M& message) const {
  return frame.sysid == vehicle_.sysid && frame.compid == vehicle_.compid && link_.from_peer() &&
         message.target_system == config_.sysid &&
         (message.target_component == config_.compid || message.target_component == 0);
}

bool Station::is_download_reply(const Frame& frame, const Message& message) const {
  if (!downloader_.active()) return false;
  if (const auto* count = std::get_if<MissionCount>(&message)) return is_mission_reply(frame, *count);
  if (const auto* item = std::get_if<MissionItemInt>(&message)) return is_mission_reply(frame, *item);
  if (const auto* ack = std::get_if<MissionAck>(&message)) return is_mission_reply(frame, *ack);
  return false;
}

bool Station::is_upload_reply(const Frame& frame, const Message& message) const {
  if (uploader_.state() != MissionUploader::State::Uploading) return false;
  if (const auto* request = std::get_if<MissionRequestInt>(&message)) return is_mission_reply(frame, *request);
  if (const auto* ack = std::get_if<MissionAck>(&message)) return is_mission_reply(frame, *ack);
  return false;
}

bool Station::is_param_reply(const Frame& frame, const Message& message) const {
  if (!params_.active()) return false;
  if (!std::holds_alternative<ParamValue>(message)) return false;
  return frame.sysid == vehicle_.sysid && frame.compid == vehicle_.compid && link_.from_peer();
}

void Station::periodic() {
  stats_.tick(now_us_);

  if (vehicle_.seen && was_online_ && !vehicle_online()) {
    was_online_ = false;
    log("link lost");
  } else if (!was_online_ && vehicle_online()) {
    was_online_ = true;
    log("link restored");
  }

  if (!sent_first_ || now_us_ - last_heartbeat_tx_us_ >= kHeartbeatPeriodUs) {
    Heartbeat hb;
    hb.type = static_cast<std::uint8_t>(MavType::Gcs);
    hb.autopilot = static_cast<std::uint8_t>(MavAutopilot::Invalid);
    hb.system_status = static_cast<std::uint8_t>(MavState::Active);
    (void)send(hb);
    last_heartbeat_tx_us_ = now_us_;
    sent_first_ = true;
  }
  if (vehicle_.seen && now_us_ - last_ping_tx_us_ >= kPingPeriodUs) {
    Ping ping;
    ping.time_usec = now_us_;
    ping.seq = ping_seq_++;
    (void)send(ping);  // target 0/0 = any system
    last_ping_tx_us_ = now_us_;
  }

  relay_uploader(uploader_.poll(now_us_));
  relay_downloader(downloader_.poll(now_us_));
  relay_params(params_.poll(now_us_));

  if (command_status_ == CommandStatus::Pending && now_us_ - command_tx_us_ >= kCommandRetryUs) {
    if (command_attempts_ >= kCommandAttempts) {
      command_status_ = CommandStatus::TimedOut;
      log(pending_label_ + ": no response");
    } else {
      pending_command_.confirmation = static_cast<std::uint8_t>(command_attempts_);
      (void)send(pending_command_);
      ++command_attempts_;
      command_tx_us_ = now_us_;
    }
  }
}

bool Station::send_command(CommandLong command, const char* label) {
  if (link_.is_replay()) {
    log("replay mode: commands are disabled");
    return false;
  }
  if (!vehicle_.seen) {
    log(std::string(label) + ": no vehicle connected");
    return false;
  }
  if (command_status_ == CommandStatus::Pending) {
    log(std::string(label) + ": previous command still pending");
    return false;
  }
  command.target_system = vehicle_.sysid;
  command.target_component = vehicle_.compid;
  if (!send(command)) {
    log(std::string(label) + ": send failed");
    return false;
  }
  pending_command_ = command;
  pending_label_ = label;
  command_status_ = CommandStatus::Pending;
  command_tx_us_ = now_us_;
  command_attempts_ = 1;
  log(std::string(label) + " sent");
  return true;
}

bool Station::arm() {
  CommandLong c;
  c.command = static_cast<std::uint16_t>(MavCmd::ComponentArmDisarm);
  c.param1 = 1.0F;
  return send_command(c, "ARM");
}

bool Station::disarm() {
  CommandLong c;
  c.command = static_cast<std::uint16_t>(MavCmd::ComponentArmDisarm);
  c.param1 = 0.0F;
  return send_command(c, "DISARM");
}

bool Station::takeoff(double altitude_m) {
  if (!vehicle_.position) {
    log("TAKEOFF: no position yet");
    return false;
  }
  // MAV_CMD_NAV_TAKEOFF carries an AMSL altitude; derive the ground level from telemetry.
  const double ground_amsl = vehicle_.position->alt_msl - vehicle_.position->alt_rel;
  CommandLong c;
  c.command = static_cast<std::uint16_t>(MavCmd::NavTakeoff);
  c.param1 = kNaN;
  c.param4 = kNaN;
  c.param5 = kNaN;
  c.param6 = kNaN;
  c.param7 = static_cast<float>(ground_amsl + altitude_m);
  return send_command(c, "TAKEOFF");
}

bool Station::land() {
  CommandLong c;
  c.command = static_cast<std::uint16_t>(MavCmd::NavLand);
  c.param4 = kNaN;
  c.param5 = kNaN;
  c.param6 = kNaN;
  return send_command(c, "LAND");
}

bool Station::return_to_launch() {
  CommandLong c;
  c.command = static_cast<std::uint16_t>(MavCmd::NavReturnToLaunch);
  return send_command(c, "RTL");
}

bool Station::start_mission() {
  CommandLong c;
  c.command = static_cast<std::uint16_t>(MavCmd::MissionStart);
  return send_command(c, "MISSION_START");
}

bool Station::transfer_ready(const std::string& label) {
  if (link_.is_replay()) {
    log("replay mode: commands are disabled");
    return false;
  }
  if (!vehicle_.seen) {
    log(label + ": no vehicle connected");
    return false;
  }
  if (uploader_.state() == MissionUploader::State::Uploading) {
    log("mission upload already in progress");
    return false;
  }
  if (downloader_.active()) {
    log("mission download already in progress");
    return false;
  }
  if (params_.active()) {
    log("parameter transfer already in progress");
    return false;
  }
  return true;
}

bool Station::download_mission() {
  if (!transfer_ready("mission download")) return false;
  log("downloading mission");
  const auto out = downloader_.start(now_us_);
  last_download_state_ = downloader_.state();
  relay_downloader(out);
  return true;
}

bool Station::upload_mission(std::vector<MissionItem> items) {
  if (!transfer_ready("mission upload")) return false;
  log("uploading mission: " + std::to_string(items.size()) + " items");
  const auto out = uploader_.start(std::move(items), now_us_);
  last_upload_state_ = MissionUploader::State::Uploading;
  relay_uploader(out);
  return uploader_.state() == MissionUploader::State::Uploading;
}

bool Station::download_params() {
  if (!transfer_ready("parameter download")) return false;
  apply_param_encoding();
  log("downloading parameters");
  const auto out = params_.start_list(now_us_);
  last_param_state_ = params_.state();
  relay_params(out);
  return params_.active();
}

bool Station::read_param(const std::string& name) {
  if (!transfer_ready("parameter read")) return false;
  apply_param_encoding();
  log("reading parameter " + name);
  const auto out = params_.start_read(name, now_us_);
  last_param_state_ = params_.state();
  relay_params(out);
  return params_.active() || params_.state() == ParamManager::State::Done;
}

bool Station::set_param(const std::string& name, double value) {
  if (!transfer_ready("parameter set")) return false;
  apply_param_encoding();
  log("setting parameter " + name);
  const auto out = params_.start_set(name, value, now_us_);
  last_param_state_ = params_.state();
  relay_params(out);
  if (params_.state() == ParamManager::State::Failed) {
    log("parameter transfer failed: " + params_.error());
    return false;
  }
  return params_.active() || params_.state() == ParamManager::State::Done;
}

}  // namespace mavgs
