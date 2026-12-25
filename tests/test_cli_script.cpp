#include <cstdio>
#include <fstream>

#include "check.hpp"
#include "harness.hpp"
#include "mavgs/cli.hpp"
#include "mavgs/script.hpp"

using namespace mavgs;
using testing_support::Harness;

namespace {

ArgParser make_parser() {
  return ArgParser("prog", "summary",
                   {{"port", "N", "port", "1"}, {"quiet", "", "quiet", ""}, {"name", "S", "name", ""}});
}

void parse(ArgParser& p, std::vector<const char*> args) {
  args.insert(args.begin(), "prog");
  p.parse(static_cast<int>(args.size()), args.data());
}

}  // namespace

TEST(cli_parses_values_flags_and_equals_form) {
  auto p = make_parser();
  parse(p, {"--port", "99", "--quiet", "--name=abc"});
  CHECK(p.has("quiet"));
  CHECK_EQ(p.get("name"), std::string("abc"));
  CHECK_NEAR(p.get_number("port", 1, 1, 65535), 99.0, 1e-9);
  CHECK_NEAR(p.get_number("missing", 7, 0, 10), 7.0, 1e-9);
}

TEST(cli_rejects_bad_input) {
  auto a = make_parser();
  CHECK_THROWS(parse(a, {"--nope"}));
  auto b = make_parser();
  CHECK_THROWS(parse(b, {"--port"}));
  auto c = make_parser();
  CHECK_THROWS(parse(c, {"positional"}));
  auto d = make_parser();
  CHECK_THROWS(parse(d, {"--quiet=1"}));
  auto e = make_parser();
  parse(e, {"--port", "abc"});
  CHECK_THROWS(e.get_number("port", 1, 1, 10));
  auto f = make_parser();
  parse(f, {"--port", "99"});
  CHECK_THROWS(f.get_number("port", 1, 1, 10));
}

TEST(cli_usage_lists_options_and_defaults) {
  const std::string usage = make_parser().usage();
  CHECK(usage.find("--port N") != std::string::npos);
  CHECK(usage.find("(default: 1)") != std::string::npos);
  CHECK(usage.find("summary") != std::string::npos);
}

TEST(script_parses_steps) {
  const auto steps = parse_script("arm,takeoff:12.5,wait:3,rtl,wait-disarmed,land,start,disarm");
  CHECK_EQ(steps.size(), std::size_t{8});
  CHECK(steps[1].kind == ScriptStep::Kind::Takeoff);
  CHECK_NEAR(steps[1].value, 12.5, 1e-9);
  CHECK(steps[2].kind == ScriptStep::Kind::Wait);
}

TEST(script_loads_mission_file_at_parse_time) {
  const std::string path = "/tmp/mavgs_test_script_mission.txt";
  std::ofstream(path) << "takeoff 10\nrtl\n";
  const auto steps = parse_script("mission:" + path);
  CHECK_EQ(steps.at(0).items.size(), std::size_t{2});
  std::remove(path.c_str());
  CHECK_THROWS(parse_script("mission:/nonexistent/m.txt"));
}

TEST(script_rejects_bad_steps) {
  CHECK_THROWS(parse_script(""));
  CHECK_THROWS(parse_script("fly"));
  CHECK_THROWS(parse_script("takeoff"));
  CHECK_THROWS(parse_script("takeoff:abc"));
  CHECK_THROWS(parse_script("arm:1"));
  CHECK_THROWS(parse_script("wait:-1"));
  CHECK_THROWS(parse_script("mission"));
  CHECK_THROWS(parse_script("verify"));
  CHECK_THROWS(parse_script("verify:/nonexistent/m.txt"));
  CHECK_THROWS(parse_script("download"));
  CHECK_THROWS(parse_script("params-save"));
  CHECK_THROWS(parse_script("params-load"));
  CHECK_THROWS(parse_script("params-diff"));
  CHECK_THROWS(parse_script("param-get"));
  CHECK_THROWS(parse_script("param-set"));
  CHECK_THROWS(parse_script("param-set:FOO"));
  CHECK_THROWS(parse_script("param-get:ABCDEFGHIJKLMNOPQ"));
}

TEST(script_runs_a_full_flight_against_the_simulator) {
  SimConfig cfg;
  cfg.speed = 10.0;
  Harness h(cfg);
  ScriptRunner script(parse_script("arm,takeoff:10,wait:6,rtl,wait-disarmed"));
  while (!script.finished() && h.now_us < 200'000'000) {
    h.run(0.02);
    script.advance(h.station);
  }
  CHECK(script.finished());
  CHECK(!script.failed());
  CHECK(!h.sim.armed());
}

TEST(script_fails_when_vehicle_rejects_a_command) {
  Harness h;
  ScriptRunner script(parse_script("takeoff:10"));  // not armed -> denied
  h.run(2);
  while (!script.finished() && h.now_us < 20'000'000) {
    h.run(0.02);
    script.advance(h.station);
  }
  CHECK(script.failed());
  CHECK(script.error().find("takeoff:10") != std::string::npos);
}

TEST(script_waits_for_link_before_first_step) {
  testing_support::LoopLink link;
  Station station(link, {});
  ScriptRunner script(parse_script("arm"));
  station.service(1, std::chrono::milliseconds(0));
  script.advance(station);
  CHECK(!script.finished());
  CHECK(link.sent.size() == 1);  // only the GCS heartbeat, no command
}

TEST(script_saves_sets_loads_and_diffs_parameters) {
  const std::string saved = "/tmp/mavgs_test_script_params.params";
  Harness h;
  ScriptRunner save(parse_script("params-save:" + saved + ",param-get:MIS_TAKEOFF_ALT,param-set:MIS_TAKEOFF_ALT=14"));
  while (!save.finished() && h.now_us < 20'000'000) {
    h.run(0.02);
    save.advance(h.station);
  }
  CHECK(save.finished());
  CHECK(!save.failed());
  CHECK_NEAR(h.sim.parameter("MIS_TAKEOFF_ALT")->value, 14.0, 1e-6);

  ScriptRunner mismatch(parse_script("params-diff:" + saved));
  while (!mismatch.finished() && h.now_us < 40'000'000) {
    h.run(0.02);
    mismatch.advance(h.station);
  }
  CHECK(mismatch.failed());
  CHECK(mismatch.error().find("parameters differ") != std::string::npos);

  ScriptRunner restore(parse_script("params-load:" + saved + ",params-diff:" + saved));
  while (!restore.finished() && h.now_us < 60'000'000) {
    h.run(0.02);
    restore.advance(h.station);
  }
  CHECK(restore.finished());
  CHECK(!restore.failed());
  CHECK_NEAR(h.sim.parameter("MIS_TAKEOFF_ALT")->value, 10.0, 1e-6);
  std::remove(saved.c_str());
}

TEST(script_param_load_rejects_unknown_names_without_writing) {
  const std::string path = "/tmp/mavgs_test_unknown_params.params";
  std::ofstream(path) << "1\t1\tNO_SUCH_PARAM\t1\t9\n";
  Harness h;
  ScriptRunner script(parse_script("params-load:" + path));
  while (!script.finished() && h.now_us < 20'000'000) {
    h.run(0.02);
    script.advance(h.station);
  }
  CHECK(script.failed());
  CHECK(script.error().find("NO_SUCH_PARAM") != std::string::npos);
  CHECK_NEAR(h.sim.parameter("MIS_TAKEOFF_ALT")->value, 10.0, 1e-6);
  std::remove(path.c_str());
}

TEST(script_uploads_verifies_and_downloads_a_mission) {
  const std::string source = "/tmp/mavgs_test_script_source.txt";
  const std::string saved = "/tmp/mavgs_test_script_saved.txt";
  std::ofstream(source) << "takeoff 10\nwaypoint 47.3977 8.5456 20 3\nrtl\n";
  Harness h;
  ScriptRunner script(parse_script("mission:" + source + ",verify:" + source + ",download:" + saved));
  while (!script.finished() && h.now_us < 20'000'000) {
    h.run(0.02);
    script.advance(h.station);
  }
  CHECK(script.finished());
  CHECK(!script.failed());
  CHECK(load_mission(saved) == load_mission(source));
  std::remove(source.c_str());
  std::remove(saved.c_str());
}

TEST(script_readback_fails_on_mismatch_and_on_empty_vehicle) {
  const std::string source = "/tmp/mavgs_test_script_expected.txt";
  std::ofstream(source) << "takeoff 10\nrtl\n";
  const auto run_script = [](const std::string& text) {
    Harness h;
    ScriptRunner script(parse_script(text));
    while (!script.finished() && h.now_us < 20'000'000) {
      h.run(0.02);
      script.advance(h.station);
    }
    return script.error();
  };
  CHECK(run_script("verify:" + source).find("mission mismatch") != std::string::npos);
  CHECK(run_script("download:/tmp/mavgs_test_unused.txt").find("no mission") != std::string::npos);
  std::remove(source.c_str());
}
