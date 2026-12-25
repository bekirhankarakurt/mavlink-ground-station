#include <cmath>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <limits>
#include <sstream>

#include "check.hpp"
#include "harness.hpp"
#include "mavgs/enums.hpp"
#include "mavgs/params.hpp"

using namespace mavgs;
using testing_support::Harness;

namespace {

std::vector<Param> parse(const std::string& text) {
  std::istringstream in(text);
  return parse_params(in);
}

int error_line(const std::string& text) {
  try {
    (void)parse(text);
  } catch (const ParamParseError& e) {
    return e.line();
  }
  return -1;
}

ParamValue listed(const Param& param, std::uint16_t index, std::uint16_t count, ParamEncoding encoding) {
  ParamValue m;
  m.param_value = encode_param_value(param.value, param.type, encoding);
  m.param_count = count;
  m.param_index = index;
  m.param_id = param.name;
  m.param_type = static_cast<std::uint8_t>(param.type);
  return m;
}

std::vector<Param> three_params() {
  return {
      Param{1, 1, "BAT_N_CELLS", MavParamType::Uint8, 4},
      Param{1, 1, "COM_DISARM_LAND", MavParamType::Int16, 2},
      Param{1, 1, "MIS_TAKEOFF_ALT", MavParamType::Real32, 10},
  };
}

bool has_event(const Station& s, const std::string& needle) {
  for (const auto& e : s.events()) {
    if (e.text.find(needle) != std::string::npos) return true;
  }
  return false;
}

}  // namespace

TEST(bytewise_and_cast_encodings_roundtrip) {
  CHECK_EQ(encoding_for_autopilot(static_cast<std::uint8_t>(MavAutopilot::Px4)), ParamEncoding::Bytewise);
  CHECK_EQ(encoding_for_autopilot(static_cast<std::uint8_t>(MavAutopilot::Ardupilot)), ParamEncoding::Cast);
  CHECK_EQ(encoding_for_autopilot(0), ParamEncoding::Bytewise);

  const float bytewise = encode_param_value(4, MavParamType::Uint8, ParamEncoding::Bytewise);
  std::uint32_t bits = 0;
  std::memcpy(&bits, &bytewise, sizeof bits);
  CHECK_EQ(bits, std::uint32_t{4});
  CHECK_EQ(decode_param_value(bytewise, MavParamType::Uint8, ParamEncoding::Bytewise), 4.0);

  const float casted = encode_param_value(4, MavParamType::Uint8, ParamEncoding::Cast);
  CHECK_NEAR(casted, 4.0, 1e-6);
  CHECK_EQ(decode_param_value(casted, MavParamType::Uint8, ParamEncoding::Cast), 4.0);

  CHECK_EQ(decode_param_value(encode_param_value(-2, MavParamType::Int8, ParamEncoding::Bytewise),
                              MavParamType::Int8, ParamEncoding::Bytewise),
           -2.0);
  CHECK_EQ(decode_param_value(encode_param_value(-2, MavParamType::Int8, ParamEncoding::Cast),
                              MavParamType::Int8, ParamEncoding::Cast),
           -2.0);
  CHECK_EQ(decode_param_value(encode_param_value(40000, MavParamType::Uint16, ParamEncoding::Bytewise),
                              MavParamType::Uint16, ParamEncoding::Bytewise),
           40000.0);
  CHECK_EQ(decode_param_value(encode_param_value(-300, MavParamType::Int16, ParamEncoding::Cast),
                              MavParamType::Int16, ParamEncoding::Cast),
           -300.0);
  CHECK_EQ(decode_param_value(encode_param_value(4000000000.0, MavParamType::Uint32, ParamEncoding::Bytewise),
                              MavParamType::Uint32, ParamEncoding::Bytewise),
           4000000000.0);
  CHECK_EQ(decode_param_value(encode_param_value(-2000000000.0, MavParamType::Int32, ParamEncoding::Bytewise),
                              MavParamType::Int32, ParamEncoding::Bytewise),
           -2000000000.0);
  CHECK_NEAR(decode_param_value(encode_param_value(12.5, MavParamType::Real32, ParamEncoding::Bytewise),
                                MavParamType::Real32, ParamEncoding::Bytewise),
             12.5, 1e-6);
}

TEST(type_limits_reject_rounding_and_64_bit) {
  CHECK(!param_value_fits_type(256, MavParamType::Uint8));
  CHECK(!param_value_fits_type(-1, MavParamType::Uint8));
  CHECK(!param_value_fits_type(1.5, MavParamType::Int32));
  CHECK(!param_value_fits_type(128, MavParamType::Int8));
  CHECK(param_value_fits_type(255, MavParamType::Uint8));
  CHECK(param_value_fits_type(-128, MavParamType::Int8));
  CHECK_THROWS(encode_param_value(256, MavParamType::Uint8, ParamEncoding::Bytewise));
  CHECK_THROWS(encode_param_value(1.5, MavParamType::Int16, ParamEncoding::Cast));
  CHECK_THROWS(decode_param_value(1.0F, MavParamType::Uint64, ParamEncoding::Bytewise));
  CHECK_THROWS(decode_param_value(1.0F, MavParamType::Real64, ParamEncoding::Cast));
  CHECK(!param_value_fits(16777217.0, MavParamType::Uint32, ParamEncoding::Cast));
  CHECK(param_value_fits(16777217.0, MavParamType::Uint32, ParamEncoding::Bytewise));
  CHECK_THROWS(encode_param_value(16777217.0, MavParamType::Uint32, ParamEncoding::Cast));
}

TEST(cast_decoding_rejects_values_outside_the_type) {
  CHECK_THROWS(decode_param_value(-1.0F, MavParamType::Uint8, ParamEncoding::Cast));
  CHECK_THROWS(decode_param_value(1e30F, MavParamType::Int32, ParamEncoding::Cast));
  CHECK_THROWS(decode_param_value(1.5F, MavParamType::Int16, ParamEncoding::Cast));
  CHECK(!param_value_fits(4294967295.0, MavParamType::Uint32, ParamEncoding::Cast));
  CHECK(!param_value_fits(2147483647.0, MavParamType::Int32, ParamEncoding::Cast));
}

TEST(parse_params_file_and_line_errors) {
  const auto params = parse(
      "# header\n"
      "\n"
      "1\t1\tBAT_N_CELLS\t4\t1\n"
      "1\t1\tMIS_TAKEOFF_ALT\t10.5\t9  # climb\n");
  CHECK_EQ(params.size(), std::size_t{2});
  CHECK_EQ(params[0].name, std::string("BAT_N_CELLS"));
  CHECK_EQ(params[0].value, 4.0);
  CHECK_NEAR(params[1].value, 10.5, 1e-6);

  CHECK_EQ(error_line("1 1 BAT_N_CELLS 4 1\n"), 1);
  CHECK_EQ(error_line("1\t1\tBAT_N_CELLS\t4\n"), 1);
  CHECK_EQ(error_line("# c\n\n1\t1\t\t4\t1\n"), 3);
  CHECK_EQ(error_line("1\t1\tABCDEFGHIJKLMNOPQ\t1\t1\n"), 1);
  CHECK_EQ(error_line("1\t1\tFOO\tabc\t9\n"), 1);
  CHECK_EQ(error_line("1\t1\tFOO\t1\t7\n"), 1);
  CHECK_EQ(error_line("1\t1\tFOO\t256\t1\n"), 1);
  CHECK_EQ(error_line("1\t1\tFOO\t1.5\t6\n"), 1);
  CHECK_EQ(error_line("1\t1\tFOO\t1\t1\n1\t1\tFOO\t2\t1\n"), 2);
  CHECK_THROWS(load_params("/nonexistent/file.params"));
}

TEST(format_and_diff_params) {
  const auto params = three_params();
  const auto restored = parse(format_params(params));
  CHECK_EQ(restored.size(), params.size());
  CHECK_EQ(restored[0].name, params[0].name);
  CHECK_EQ(restored[2].value, params[2].value);
  CHECK(params_difference(params, params).empty());

  auto changed = params;
  changed[0].value = 6;
  const auto diffs = params_difference(params, changed);
  CHECK_EQ(diffs.size(), std::size_t{1});
  CHECK(diffs.at(0).find("BAT_N_CELLS") != std::string::npos);

  auto missing = params;
  missing.pop_back();
  CHECK(params_difference(params, missing).back().find("not on vehicle") != std::string::npos);
}

TEST(validate_load_rejects_unknown_without_selecting_writes) {
  const auto vehicle = three_params();
  auto file = vehicle;
  file.push_back(Param{1, 1, "NO_SUCH_PARAM", MavParamType::Real32, 1});
  const auto error = validate_param_load(file, vehicle, ParamEncoding::Bytewise);
  CHECK(error.has_value());
  CHECK(error->find("NO_SUCH_PARAM") != std::string::npos);

  auto typed = vehicle;
  typed[0].type = MavParamType::Real32;
  CHECK(validate_param_load(typed, vehicle, ParamEncoding::Bytewise).has_value());

  auto same = vehicle;
  CHECK(!validate_param_load(same, vehicle, ParamEncoding::Bytewise).has_value());
  CHECK(params_to_set(same, vehicle).empty());
  same[2].value = 12;
  CHECK_EQ(params_to_set(same, vehicle).size(), std::size_t{1});
}

TEST(manager_downloads_out_of_order_and_duplicates) {
  const auto items = three_params();
  ParamManager mgr(1, 1);
  const auto first = mgr.start_list(0);
  CHECK_EQ(first.size(), std::size_t{1});
  CHECK(std::holds_alternative<ParamRequestList>(first[0]));

  CHECK(mgr.on_message(listed(items[2], 2, 3, ParamEncoding::Bytewise), 10).empty());
  CHECK(mgr.on_message(listed(items[0], 0, 3, ParamEncoding::Bytewise), 20).empty());
  CHECK(mgr.on_message(listed(items[0], 0, 3, ParamEncoding::Bytewise), 30).empty());  // duplicate
  CHECK_EQ(mgr.received(), std::size_t{2});
  CHECK(mgr.on_message(listed(items[1], 1, 3, ParamEncoding::Bytewise), 40).empty());
  CHECK(mgr.state() == ParamManager::State::Done);
  CHECK_EQ(mgr.params().size(), std::size_t{3});
  CHECK_EQ(mgr.params()[1].name, std::string("COM_DISARM_LAND"));
}

TEST(manager_rerequests_missing_indices_after_loss) {
  const auto items = three_params();
  ParamManager mgr(1, 1);
  (void)mgr.start_list(0);
  (void)mgr.on_message(listed(items[0], 0, 3, ParamEncoding::Bytewise), 0);
  CHECK(mgr.poll(ParamManager::kRetryUs - 1).empty());
  const auto retry = mgr.poll(ParamManager::kRetryUs);
  CHECK_EQ(retry.size(), std::size_t{1});
  CHECK(std::holds_alternative<ParamRequestRead>(retry[0]));
  CHECK_EQ(std::get<ParamRequestRead>(retry[0]).param_index, std::int16_t{1});
  CHECK(mgr.state() == ParamManager::State::Fetching);
  const auto next = mgr.on_message(listed(items[1], 1, 3, ParamEncoding::Bytewise), ParamManager::kRetryUs + 1);
  CHECK_EQ(std::get<ParamRequestRead>(next.at(0)).param_index, std::int16_t{2});
  (void)mgr.on_message(listed(items[2], 2, 3, ParamEncoding::Bytewise), ParamManager::kRetryUs + 2);
  CHECK(mgr.state() == ParamManager::State::Done);
}

TEST(manager_times_out_when_list_never_arrives) {
  ParamManager mgr(1, 1);
  (void)mgr.start_list(0);
  std::uint64_t t = 0;
  for (int i = 0; i < ParamManager::kMaxRetries; ++i) {
    t += ParamManager::kRetryUs;
    const auto retry = mgr.poll(t);
    CHECK_EQ(retry.size(), std::size_t{1});
    CHECK(std::holds_alternative<ParamRequestList>(retry[0]));
  }
  CHECK(mgr.poll(t + ParamManager::kRetryUs).empty());
  CHECK(mgr.state() == ParamManager::State::Failed);
}

TEST(manager_reads_and_sets_with_echo) {
  ParamManager mgr(1, 1);
  const auto read = mgr.start_read("BAT_N_CELLS", 0);
  CHECK_EQ(std::get<ParamRequestRead>(read.at(0)).param_id, std::string("BAT_N_CELLS"));
  Param cell{1, 1, "BAT_N_CELLS", MavParamType::Uint8, 4};
  (void)mgr.on_message(listed(cell, 3, 10, ParamEncoding::Bytewise), 10);
  CHECK(mgr.state() == ParamManager::State::Done);
  CHECK_EQ(mgr.result().value, 4.0);

  const auto set = mgr.start_set("BAT_N_CELLS", 6, 20);
  CHECK(std::holds_alternative<ParamSet>(set.at(0)));
  cell.value = 5;  // vehicle refused
  (void)mgr.on_message(listed(cell, 3, 10, ParamEncoding::Bytewise), 30);
  CHECK(mgr.state() == ParamManager::State::Setting);  // may be a stale reply: retry first
  std::uint64_t now = 20;
  for (int i = 0; i <= ParamManager::kMaxRetries; ++i) {
    now += ParamManager::kRetryUs;
    (void)mgr.poll(now);
  }
  CHECK(mgr.state() == ParamManager::State::Failed);
  CHECK(mgr.error().find("echoed") != std::string::npos);

  ParamManager ok(1, 1);
  (void)ok.start_read("BAT_N_CELLS", 0);
  cell.value = 4;
  (void)ok.on_message(listed(cell, 3, 10, ParamEncoding::Bytewise), 10);
  (void)ok.start_set("BAT_N_CELLS", 6, 20);
  (void)ok.on_message(listed(cell, 3, 10, ParamEncoding::Bytewise), 25);  // late duplicate of the read
  cell.value = 6;
  (void)ok.on_message(listed(cell, 3, 10, ParamEncoding::Bytewise), 30);
  CHECK(ok.state() == ParamManager::State::Done);
}

TEST(manager_rejects_set_that_does_not_fit) {
  ParamManager mgr(1, 1);
  (void)mgr.start_read("BAT_N_CELLS", 0);
  Param cell{1, 1, "BAT_N_CELLS", MavParamType::Uint8, 4};
  (void)mgr.on_message(listed(cell, 3, 10, ParamEncoding::Bytewise), 10);
  CHECK(mgr.start_set("BAT_N_CELLS", 300, 20).empty());
  CHECK(mgr.state() == ParamManager::State::Failed);
  CHECK(mgr.error().find("does not fit") != std::string::npos);
}

TEST(manager_rejects_64_bit_value) {
  ParamManager mgr(1, 1);
  (void)mgr.start_list(0);
  ParamValue wire;
  wire.param_value = 1.0F;
  wire.param_count = 1;
  wire.param_index = 0;
  wire.param_id = "WIDE";
  wire.param_type = static_cast<std::uint8_t>(MavParamType::Uint64);
  CHECK(mgr.on_message(wire, 10).empty());
  CHECK(mgr.state() == ParamManager::State::Failed);
  CHECK(mgr.error().find("64-bit") != std::string::npos);
}

TEST(station_downloads_reads_sets_and_saves_against_simulator) {
  Harness h;
  h.run(2);
  CHECK(h.station.download_params());
  CHECK(h.run_until([&] { return h.station.params().state() == ParamManager::State::Done; }, 5));
  CHECK_EQ(h.station.params().params().size(), h.sim.parameters().size());
  CHECK(find_param(h.station.params().params(), "ABCDEFGHIJKLMNOP") != nullptr);
  CHECK(has_event(h.station, "parameters downloaded"));

  CHECK(h.station.read_param("MIS_TAKEOFF_ALT"));
  CHECK(h.run_until([&] { return h.station.params().state() == ParamManager::State::Done; }, 3));
  CHECK_NEAR(h.station.params().result().value, 10.0, 1e-6);

  CHECK(h.station.set_param("MIS_TAKEOFF_ALT", 18));
  CHECK(h.run_until([&] { return h.station.params().state() == ParamManager::State::Done; }, 3));
  CHECK_NEAR(h.sim.parameter("MIS_TAKEOFF_ALT")->value, 18.0, 1e-6);

  CHECK(!h.station.set_param("BAT_N_CELLS", 1.5));
  CHECK(h.station.params().state() == ParamManager::State::Failed);

  const std::string path = "/tmp/mavgs_test_params.params";
  save_params(path, h.station.params().params());
  auto loaded = load_params(path);
  CHECK_EQ(loaded.size(), h.sim.parameters().size());
  std::remove(path.c_str());
}

TEST(station_param_download_survives_loss) {
  SimConfig cfg;
  cfg.loss = 0.3;
  cfg.seed = 4;
  Harness h(cfg);
  h.run(3);
  CHECK(h.station.download_params());
  CHECK(h.run_until([&] { return !h.station.params().active(); }, 40));
  CHECK(h.station.params().state() == ParamManager::State::Done);
  CHECK_EQ(h.station.params().params().size(), h.sim.parameters().size());
}

TEST(station_param_replies_only_from_command_peer) {
  testing_support::LoopLink link;
  Station station(link, {});
  Packer vehicle(1, 1);
  Packer other(2, 1);
  Heartbeat hb;
  hb.type = 2;
  hb.autopilot = 12;
  link.inbox.push_back(vehicle.pack(hb));
  station.service(1'000'000, std::chrono::milliseconds(0));
  CHECK(station.download_params());

  ParamValue value;
  value.param_value = encode_param_value(4, MavParamType::Uint8, ParamEncoding::Bytewise);
  value.param_count = 1;
  value.param_index = 0;
  value.param_id = "BAT_N_CELLS";
  value.param_type = 1;
  link.inbox.push_back(other.pack(value));
  station.service(1'100'000, std::chrono::milliseconds(0));
  CHECK(station.params().state() == ParamManager::State::Listing);

  link.set_from_peer(false);
  link.inbox.push_back(vehicle.pack(value));
  station.service(1'200'000, std::chrono::milliseconds(0));
  CHECK(station.params().state() == ParamManager::State::Listing);

  link.set_from_peer(true);
  link.inbox.push_back(vehicle.pack(value));
  station.service(1'300'000, std::chrono::milliseconds(0));
  CHECK(station.params().state() == ParamManager::State::Done);
}

TEST(save_keeps_existing_file_when_format_fails) {
  const std::string path = "/tmp/mavgs_test_save_params.params";
  const auto params = three_params();
  save_params(path, params);
  auto bad = params;
  bad[0].name = "ABCDEFGHIJKLMNOPQ";
  bool threw = false;
  try {
    save_params(path, bad);
  } catch (const std::runtime_error&) {
    threw = true;
  }
  CHECK(threw);
  CHECK_EQ(load_params(path).size(), params.size());
  std::remove(path.c_str());
}
