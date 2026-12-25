#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include "mavgs/mission.hpp"
#include "mavgs/station.hpp"

namespace mavgs {

struct ScriptStep {
  enum class Kind : std::uint8_t {
    Arm,
    Disarm,
    Takeoff,
    Land,
    Rtl,
    StartMission,
    UploadMission,
    VerifyMission,
    DownloadMission,
    Wait,
    WaitDisarmed,
    ParamsSave,
    ParamsLoad,
    ParamsDiff,
    ParamGet,
    ParamSet
  };
  Kind kind = Kind::Wait;
  double value = 0;                ///< altitude (Takeoff) or seconds (Wait)
  std::vector<MissionItem> items;  ///< UploadMission, VerifyMission
  std::string path;                ///< DownloadMission, ParamsSave, ParamsLoad, ParamsDiff
  std::string name;                ///< ParamGet, ParamSet
  std::string label;
};

/// Parses a comma-separated step list:
/// @code
/// arm, disarm, takeoff:<alt_m>, land, rtl, start, mission:<file>,
/// verify:<file>, download:<file>, wait:<s>, wait-disarmed,
/// params-save:<file>, params-load:<file>, params-diff:<file>,
/// param-get:<name>, param-set:<name>=<value>
/// @endcode
/// `verify` compares the vehicle's mission with a file, `download` saves it to one.
/// `params-diff` exits with failure when the file and the vehicle differ.
/// Mission files to upload or verify are read at parse time. Parameter files to load
/// or diff are read when the step runs, so a preceding params-save can create them.
/// Throws std::invalid_argument.
[[nodiscard]] std::vector<ScriptStep> parse_script(const std::string& text);

/// Runs steps one at a time against a Station, waiting for each command to be
/// acknowledged before moving on. Call advance() after every Station::service().
class ScriptRunner {
 public:
  explicit ScriptRunner(std::vector<ScriptStep> steps) : steps_(std::move(steps)) {}

  void advance(Station& station);

  [[nodiscard]] bool finished() const { return failed_ || index_ >= steps_.size(); }
  [[nodiscard]] bool failed() const { return failed_; }
  [[nodiscard]] const std::string& error() const { return error_; }

 private:
  void next();
  void fail(const std::string& reason);
  void finish_readback(Station& station);
  void finish_params(Station& station);
  void start_next_set(Station& station);

  std::vector<ScriptStep> steps_;
  std::size_t index_ = 0;
  bool issued_ = false;
  bool saw_armed_ = false;
  std::uint64_t deadline_us_ = 0;
  bool failed_ = false;
  std::string error_;
  std::vector<Param> pending_sets_;
  std::vector<Param> file_params_;
  std::size_t set_index_ = 0;
  bool applying_sets_ = false;
};

}  // namespace mavgs
