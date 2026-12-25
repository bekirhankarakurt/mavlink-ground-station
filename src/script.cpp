#include "mavgs/script.hpp"

#include <cmath>
#include <cstdlib>
#include <sstream>
#include <stdexcept>

namespace mavgs {

std::vector<ScriptStep> parse_script(const std::string& text) {
  std::vector<ScriptStep> steps;
  std::istringstream in(text);
  for (std::string token; std::getline(in, token, ',');) {
    const auto colon = token.find(':');
    const std::string name = token.substr(0, colon);
    const std::string arg = colon == std::string::npos ? "" : token.substr(colon + 1);
    ScriptStep step;
    step.label = token;

    const auto number = [&](double lo, double hi) {
      char* end = nullptr;
      const double value = std::strtod(arg.c_str(), &end);
      if (arg.empty() || *end != '\0' || value < lo || value > hi) {
        throw std::invalid_argument("script step '" + token + "' needs a number in [" +
                                    std::to_string(static_cast<int>(lo)) + ", " +
                                    std::to_string(static_cast<int>(hi)) + "]");
      }
      return value;
    };
    const auto no_arg = [&] {
      if (colon != std::string::npos) throw std::invalid_argument("script step '" + token + "' takes no argument");
    };

    if (name == "arm") { no_arg(); step.kind = ScriptStep::Kind::Arm; }
    else if (name == "disarm") { no_arg(); step.kind = ScriptStep::Kind::Disarm; }
    else if (name == "land") { no_arg(); step.kind = ScriptStep::Kind::Land; }
    else if (name == "rtl") { no_arg(); step.kind = ScriptStep::Kind::Rtl; }
    else if (name == "start") { no_arg(); step.kind = ScriptStep::Kind::StartMission; }
    else if (name == "wait-disarmed") { no_arg(); step.kind = ScriptStep::Kind::WaitDisarmed; }
    else if (name == "takeoff") { step.kind = ScriptStep::Kind::Takeoff; step.value = number(1, 10000); }
    else if (name == "wait") { step.kind = ScriptStep::Kind::Wait; step.value = number(0, 86400); }
    else if (name == "mission" || name == "verify" || name == "download") {
      if (arg.empty()) {
        throw std::invalid_argument("script step '" + name + "' needs an argument: <step>:<file>");
      }
      if (name == "download") {
        step.kind = ScriptStep::Kind::DownloadMission;
        step.path = arg;
      } else {
        step.kind = name == "mission" ? ScriptStep::Kind::UploadMission : ScriptStep::Kind::VerifyMission;
        step.items = load_mission(arg);
      }
    } else if (name == "params-save" || name == "params-load" || name == "params-diff") {
      if (arg.empty()) {
        throw std::invalid_argument("script step '" + name + "' needs an argument: <step>:<file>");
      }
      if (name == "params-save") {
        step.kind = ScriptStep::Kind::ParamsSave;
        step.path = arg;
      } else {
        step.kind = name == "params-load" ? ScriptStep::Kind::ParamsLoad : ScriptStep::Kind::ParamsDiff;
        step.path = arg;
      }
    } else if (name == "param-get") {
      if (arg.empty() || arg.size() > kParamIdMax) {
        throw std::invalid_argument("script step 'param-get' needs a parameter name of 1..16 characters");
      }
      step.kind = ScriptStep::Kind::ParamGet;
      step.name = arg;
    } else if (name == "param-set") {
      const auto eq = arg.find('=');
      if (eq == std::string::npos || eq == 0 || eq + 1 >= arg.size()) {
        throw std::invalid_argument("script step 'param-set' needs NAME=VALUE");
      }
      step.name = arg.substr(0, eq);
      if (step.name.size() > kParamIdMax) {
        throw std::invalid_argument("script step 'param-set' name is longer than 16 characters");
      }
      const std::string value_text = arg.substr(eq + 1);
      char* end = nullptr;
      step.value = std::strtod(value_text.c_str(), &end);
      if (value_text.empty() || *end != '\0' || !std::isfinite(step.value)) {
        throw std::invalid_argument("script step '" + token + "' needs a finite number");
      }
      step.kind = ScriptStep::Kind::ParamSet;
    } else {
      throw std::invalid_argument("unknown script step '" + token + "'");
    }
    steps.push_back(std::move(step));
  }
  if (steps.empty()) throw std::invalid_argument("script is empty");
  return steps;
}

void ScriptRunner::next() {
  ++index_;
  issued_ = false;
  applying_sets_ = false;
  pending_sets_.clear();
  file_params_.clear();
  set_index_ = 0;
}

void ScriptRunner::fail(const std::string& reason) {
  failed_ = true;
  error_ = "script step '" + steps_[index_].label + "': " + reason;
}

void ScriptRunner::finish_readback(Station& station) {
  const ScriptStep& step = steps_[index_];
  const auto& items = station.downloader().items();
  const std::string count = std::to_string(items.size()) + " items";
  if (step.kind == ScriptStep::Kind::VerifyMission) {
    if (const auto difference = mission_difference(step.items, items)) {
      fail("mission mismatch: " + *difference);
      return;
    }
    station.note("mission verified: " + count + " match");
  } else {
    if (items.empty()) {
      fail("vehicle has no mission");
      return;
    }
    try {
      save_mission(step.path, items);
    } catch (const std::runtime_error& e) {
      fail(e.what());
      return;
    }
    station.note("mission saved to " + step.path + ": " + count);
  }
  next();
}

void ScriptRunner::advance(Station& station) {
  if (finished()) return;
  if (index_ == 0 && !issued_ && !station.vehicle_online()) return;  // wait for the link first

  const ScriptStep& step = steps_[index_];
  const auto now = station.now_us();

  switch (step.kind) {
    case ScriptStep::Kind::Arm:
    case ScriptStep::Kind::Disarm:
    case ScriptStep::Kind::Takeoff:
    case ScriptStep::Kind::Land:
    case ScriptStep::Kind::Rtl:
    case ScriptStep::Kind::StartMission: {
      if (!issued_) {
        bool sent = false;
        switch (step.kind) {
          case ScriptStep::Kind::Arm: sent = station.arm(); break;
          case ScriptStep::Kind::Disarm: sent = station.disarm(); break;
          case ScriptStep::Kind::Takeoff: sent = station.takeoff(step.value); break;
          case ScriptStep::Kind::Land: sent = station.land(); break;
          case ScriptStep::Kind::Rtl: sent = station.return_to_launch(); break;
          default: sent = station.start_mission(); break;
        }
        if (!sent) {
          fail("could not be sent");
          return;
        }
        issued_ = true;
        return;
      }
      switch (station.command_status()) {
        case CommandStatus::Accepted: next(); break;
        case CommandStatus::Rejected: fail("rejected by vehicle"); break;
        case CommandStatus::TimedOut: fail("no response from vehicle"); break;
        default: break;
      }
      break;
    }
    case ScriptStep::Kind::UploadMission:
      if (!issued_) {
        if (!station.upload_mission(step.items)) {
          fail("upload could not start");
          return;
        }
        issued_ = true;
        return;
      }
      if (station.uploader().state() == MissionUploader::State::Done) {
        next();
      } else if (station.uploader().state() == MissionUploader::State::Failed) {
        fail(station.uploader().error());
      }
      break;
    case ScriptStep::Kind::VerifyMission:
    case ScriptStep::Kind::DownloadMission:
      if (!issued_) {
        if (!station.download_mission()) {
          fail("download could not start");
          return;
        }
        issued_ = true;
        return;
      }
      if (station.downloader().state() == MissionDownloader::State::Done) {
        finish_readback(station);
      } else if (station.downloader().state() == MissionDownloader::State::Failed) {
        fail(station.downloader().error());
      }
      break;
    case ScriptStep::Kind::Wait:
      if (!issued_) {
        deadline_us_ = now + static_cast<std::uint64_t>(step.value * 1e6);
        issued_ = true;
      }
      if (now >= deadline_us_) next();
      break;
    case ScriptStep::Kind::WaitDisarmed:
      issued_ = true;
      saw_armed_ = saw_armed_ || station.vehicle().armed();
      if (saw_armed_ && !station.vehicle().armed()) {
        saw_armed_ = false;
        next();
      }
      break;
    case ScriptStep::Kind::ParamsSave:
    case ScriptStep::Kind::ParamsLoad:
    case ScriptStep::Kind::ParamsDiff:
    case ScriptStep::Kind::ParamGet:
    case ScriptStep::Kind::ParamSet:
      if (applying_sets_) {
        if (station.params().state() == ParamManager::State::Done) {
          ++set_index_;
          start_next_set(station);
        } else if (station.params().state() == ParamManager::State::Failed) {
          fail(station.params().error());
        }
        break;
      }
      if (!issued_) {
        if (step.kind == ScriptStep::Kind::ParamsLoad || step.kind == ScriptStep::Kind::ParamsDiff) {
          try {
            file_params_ = load_params(step.path);
          } catch (const std::exception& e) {
            fail(e.what());
            return;
          }
        }
        bool started = false;
        if (step.kind == ScriptStep::Kind::ParamGet) {
          started = station.read_param(step.name);
        } else if (step.kind == ScriptStep::Kind::ParamSet) {
          started = station.set_param(step.name, step.value);
        } else {
          started = station.download_params();
        }
        if (!started) {
          fail("parameter transfer could not start");
          return;
        }
        issued_ = true;
        return;
      }
      if (station.params().state() == ParamManager::State::Done) {
        finish_params(station);
      } else if (station.params().state() == ParamManager::State::Failed) {
        fail(station.params().error());
      }
      break;
  }
}

void ScriptRunner::start_next_set(Station& station) {
  if (set_index_ >= pending_sets_.size()) {
    station.note("parameters loaded: " + std::to_string(pending_sets_.size()) + " changed");
    next();
    return;
  }
  const Param& param = pending_sets_[set_index_];
  if (!station.set_param(param.name, param.value)) {
    fail("parameter set could not start");
  }
}

void ScriptRunner::finish_params(Station& station) {
  const ScriptStep& step = steps_[index_];
  if (step.kind == ScriptStep::Kind::ParamGet || step.kind == ScriptStep::Kind::ParamSet) {
    next();
    return;
  }
  const auto& vehicle = station.params().params();
  if (step.kind == ScriptStep::Kind::ParamsSave) {
    try {
      save_params(step.path, vehicle);
    } catch (const std::runtime_error& e) {
      fail(e.what());
      return;
    }
    station.note("parameters saved to " + step.path + ": " + std::to_string(vehicle.size()));
    next();
    return;
  }
  if (step.kind == ScriptStep::Kind::ParamsDiff) {
    const auto diffs = params_difference(file_params_, vehicle);
    if (!diffs.empty()) {
      std::string text = "parameters differ";
      for (const auto& line : diffs) text += "; " + line;
      fail(text);
      return;
    }
    station.note("parameters match " + step.path);
    next();
    return;
  }
  if (const auto problem = validate_param_load(file_params_, vehicle, station.param_encoding())) {
    fail(*problem);
    return;
  }
  pending_sets_ = params_to_set(file_params_, vehicle);
  set_index_ = 0;
  if (pending_sets_.empty()) {
    station.note("parameters loaded: 0 changed");
    next();
    return;
  }
  applying_sets_ = true;
  start_next_set(station);
}

}  // namespace mavgs
