#include <cstdio>
#include <limits>
#include <sstream>

#include "check.hpp"
#include "mavgs/enums.hpp"
#include "mavgs/mission.hpp"

using namespace mavgs;

namespace {

std::vector<MissionItem> parse(const std::string& text) {
  std::istringstream in(text);
  return parse_mission(in);
}

int error_line(const std::string& text) {
  try {
    (void)parse(text);
  } catch (const MissionParseError& e) {
    return e.line();
  }
  return -1;
}

std::vector<MissionItem> three_items() {
  return parse("takeoff 10\nwaypoint 47.4 8.5 20\nrtl\n");
}

MissionItemInt item_reply(const std::vector<MissionItem>& items, std::uint16_t seq) {
  return to_wire(items.at(seq), seq, 255, 190);
}

/// The item sequence number asked for by a single-message reply, or -1.
int requested(const std::vector<Message>& out) {
  if (out.size() != 1 || !std::holds_alternative<MissionRequestInt>(out[0])) return -1;
  return std::get<MissionRequestInt>(out[0]).seq;
}

/// The result code of a single MISSION_ACK reply, or -1.
int acked(const std::vector<Message>& out) {
  if (out.size() != 1 || !std::holds_alternative<MissionAck>(out[0])) return -1;
  return std::get<MissionAck>(out[0]).type;
}

}  // namespace

TEST(parse_valid_mission_with_comments_and_case) {
  const auto items = parse(
      "# header\n\n"
      "TAKEOFF 15   # climb\n"
      "waypoint 47.3977420 8.5455940 20 5\n"
      "land 47.4 8.5\n"
      "land\n"
      "rtl\n");
  CHECK_EQ(items.size(), std::size_t{5});
  CHECK_EQ(items[0].command, std::uint16_t{22});
  CHECK_NEAR(items[0].z, 15.0, 1e-6);
  CHECK_EQ(items[1].command, std::uint16_t{16});
  CHECK_EQ(items[1].x, 473977420);
  CHECK_EQ(items[1].y, 85455940);
  CHECK_NEAR(items[1].param1, 5.0, 1e-6);
  CHECK_EQ(items[1].frame, std::uint8_t{6});
  CHECK_EQ(items[2].command, std::uint16_t{21});
  CHECK_EQ(items[3].x, 0);
  CHECK_EQ(items[4].command, std::uint16_t{20});
  CHECK_EQ(items[4].frame, std::uint8_t{2});
}

TEST(parse_reports_line_numbers_for_errors) {
  CHECK_EQ(error_line("takeoff 10\nfly 1 2 3\n"), 2);
  CHECK_EQ(error_line("takeoff\n"), 1);
  CHECK_EQ(error_line("# c\n\nwaypoint 91 0 10\n"), 3);
  CHECK_EQ(error_line("waypoint 10 181 10\n"), 1);
  CHECK_EQ(error_line("waypoint 10 20 abc\n"), 1);
  CHECK_EQ(error_line("waypoint 10 20 0\n"), 1);
  CHECK_EQ(error_line("takeoff 10\nrtl now\n"), 2);
  CHECK_EQ(error_line("land 10\n"), 1);
  CHECK_EQ(error_line("waypoint 1 2 10 -4\n"), 1);
}

TEST(parse_rejects_empty_mission) {
  CHECK_THROWS(parse("# nothing\n\n"));
  CHECK_THROWS(load_mission("/nonexistent/mission.txt"));
}

TEST(parse_rejects_oversized_mission) {
  std::string text;
  for (std::size_t i = 0; i <= kMaxMissionItems; ++i) text += "takeoff 5\n";
  CHECK_THROWS(parse(text));
}

TEST(uploader_completes_full_handshake) {
  MissionUploader up(1, 1);
  const auto first = up.start(three_items(), 0);
  CHECK_EQ(first.size(), std::size_t{1});
  CHECK_EQ(std::get<MissionCount>(first[0]).count, std::uint16_t{3});
  CHECK(up.state() == MissionUploader::State::Uploading);

  for (std::uint16_t seq = 0; seq < 3; ++seq) {
    const auto reply = up.on_message(MissionRequestInt{seq, 255, 190}, 1000);
    CHECK_EQ(reply.size(), std::size_t{1});
    const auto& item = std::get<MissionItemInt>(reply[0]);
    CHECK_EQ(item.seq, seq);
    CHECK_EQ(item.current, static_cast<std::uint8_t>(seq == 0 ? 1 : 0));
    CHECK_EQ(item.target_system, std::uint8_t{1});
  }
  CHECK(up.on_message(MissionAck{255, 190, 0}, 2000).empty());
  CHECK(up.state() == MissionUploader::State::Done);
  CHECK_EQ(up.sent(), std::size_t{3});
}

TEST(uploader_retries_then_times_out) {
  MissionUploader up(1, 1);
  (void)up.start(three_items(), 0);
  CHECK(up.poll(500'000).empty());
  std::uint64_t t = 0;
  for (int i = 0; i < MissionUploader::kMaxRetries; ++i) {
    t += MissionUploader::kRetryUs;
    const auto retry = up.poll(t);
    CHECK_EQ(retry.size(), std::size_t{1});
    CHECK(std::holds_alternative<MissionCount>(retry[0]));
  }
  t += MissionUploader::kRetryUs;
  CHECK(up.poll(t).empty());
  CHECK(up.state() == MissionUploader::State::Failed);
  CHECK(up.error().find("timed out") != std::string::npos);
}

TEST(uploader_resends_requested_item_on_retry) {
  MissionUploader up(1, 1);
  (void)up.start(three_items(), 0);
  (void)up.on_message(MissionRequestInt{0, 255, 190}, 10);
  const auto retry = up.poll(10 + MissionUploader::kRetryUs);
  CHECK(std::holds_alternative<MissionItemInt>(retry.at(0)));
}

TEST(uploader_fails_on_rejection_and_bad_request) {
  MissionUploader a(1, 1);
  (void)a.start(three_items(), 0);
  (void)a.on_message(MissionAck{255, 190, 1}, 5);
  CHECK(a.state() == MissionUploader::State::Failed);

  MissionUploader b(1, 1);
  (void)b.start(three_items(), 0);
  CHECK(b.on_message(MissionRequestInt{9, 255, 190}, 5).empty());
  CHECK(b.state() == MissionUploader::State::Failed);

  MissionUploader c(1, 1);
  CHECK(c.start({}, 0).empty());
  CHECK(c.state() == MissionUploader::State::Failed);
}

TEST(uploader_ignores_success_before_every_item_was_sent) {
  MissionUploader up(1, 1);
  const Message accepted = MissionAck{255, 190, 0};
  (void)up.start(three_items(), 0);
  CHECK(up.on_message(accepted, 10).empty());
  CHECK(up.state() == MissionUploader::State::Uploading);
  CHECK_EQ(up.sent(), std::size_t{0});

  // The stray ACK does not postpone the retry of the count.
  const auto retry = up.poll(MissionUploader::kRetryUs);
  CHECK(std::holds_alternative<MissionCount>(retry.at(0)));

  for (std::uint16_t seq = 0; seq < 3; ++seq) {
    CHECK(up.on_message(accepted, 2'000'000).empty());
    CHECK(up.state() == MissionUploader::State::Uploading);
    CHECK_EQ(up.sent(), std::size_t{seq});
    CHECK_EQ(up.on_message(MissionRequestInt{seq, 255, 190}, 2'000'000).size(), std::size_t{1});
  }
  (void)up.on_message(accepted, 2'000'000);
  CHECK(up.state() == MissionUploader::State::Done);
}

TEST(uploader_does_not_count_repeated_or_skipping_requests) {
  MissionUploader up(1, 1);
  (void)up.start(three_items(), 0);
  // Left over from the previous upload: a request for the final item and its ACK.
  CHECK_EQ(up.on_message(MissionRequestInt{2, 255, 190}, 10).size(), std::size_t{1});
  (void)up.on_message(MissionAck{255, 190, 0}, 10);
  CHECK(up.state() == MissionUploader::State::Uploading);
  CHECK_EQ(up.sent(), std::size_t{0});

  for (const std::uint16_t seq : std::vector<std::uint16_t>{0, 0, 1, 1}) {
    (void)up.on_message(MissionRequestInt{seq, 255, 190}, 20);
  }
  (void)up.on_message(MissionAck{255, 190, 0}, 20);
  CHECK(up.state() == MissionUploader::State::Uploading);
  CHECK_EQ(up.sent(), std::size_t{2});

  (void)up.on_message(MissionRequestInt{2, 255, 190}, 30);
  (void)up.on_message(MissionAck{255, 190, 0}, 30);
  CHECK(up.state() == MissionUploader::State::Done);
}

TEST(uploader_accepts_a_refusal_at_any_time) {
  for (std::uint16_t sent = 0; sent <= 3; ++sent) {
    MissionUploader up(1, 1);
    (void)up.start(three_items(), 0);
    for (std::uint16_t seq = 0; seq < sent; ++seq) (void)up.on_message(MissionRequestInt{seq, 255, 190}, 10);
    (void)up.on_message(MissionAck{255, 190, 4}, 20);
    CHECK(up.state() == MissionUploader::State::Failed);
    CHECK(up.error().find("result 4") != std::string::npos);
  }
}

TEST(uploader_ignores_traffic_when_idle) {
  MissionUploader up(1, 1);
  CHECK(up.on_message(MissionRequestInt{0, 255, 190}, 0).empty());
  CHECK(up.poll(10'000'000).empty());
  CHECK(up.state() == MissionUploader::State::Idle);
}

TEST(downloader_completes_full_handshake) {
  const auto items = three_items();
  MissionDownloader down(1, 1);
  const auto first = down.start(0);
  CHECK_EQ(first.size(), std::size_t{1});
  CHECK_EQ(std::get<MissionRequestList>(first.at(0)).target_system, std::uint8_t{1});
  CHECK(down.state() == MissionDownloader::State::Counting);

  CHECK_EQ(requested(down.on_message(MissionCount{3, 255, 190}, 10)), 0);
  CHECK_EQ(down.total(), std::size_t{3});
  CHECK_EQ(requested(down.on_message(item_reply(items, 0), 20)), 1);
  CHECK_EQ(requested(down.on_message(item_reply(items, 1), 30)), 2);
  CHECK(down.active());
  CHECK_EQ(acked(down.on_message(item_reply(items, 2), 40)), 0);
  CHECK(down.state() == MissionDownloader::State::Done);
  CHECK(down.items() == items);
  CHECK(down.poll(100'000'000).empty());
}

TEST(downloader_accepts_an_empty_mission) {
  MissionDownloader down(1, 1);
  (void)down.start(0);
  CHECK_EQ(acked(down.on_message(MissionCount{0, 255, 190}, 10)), 0);
  CHECK(down.state() == MissionDownloader::State::Done);
  CHECK(down.items().empty());
}

TEST(downloader_requests_a_lost_item_again) {
  const auto items = three_items();
  MissionDownloader down(1, 1);
  (void)down.start(0);
  (void)down.on_message(MissionCount{3, 255, 190}, 0);
  (void)down.on_message(item_reply(items, 0), 0);
  CHECK(down.poll(MissionDownloader::kRetryUs - 1).empty());
  CHECK_EQ(requested(down.poll(MissionDownloader::kRetryUs)), 1);
  CHECK_EQ(requested(down.on_message(item_reply(items, 1), MissionDownloader::kRetryUs + 1)), 2);
}

TEST(downloader_drops_duplicate_and_out_of_order_items) {
  const auto items = three_items();
  MissionDownloader down(1, 1);
  (void)down.start(0);
  CHECK(down.on_message(item_reply(items, 0), 0).empty());  // before the count
  (void)down.on_message(MissionCount{3, 255, 190}, 0);
  CHECK(down.on_message(item_reply(items, 2), 0).empty());  // ahead
  CHECK_EQ(requested(down.on_message(item_reply(items, 0), 0)), 1);
  CHECK(down.on_message(item_reply(items, 0), 0).empty());         // duplicate
  CHECK(down.on_message(MissionCount{3, 255, 190}, 0).empty());    // duplicate count
  CHECK(down.on_message(MissionAck{255, 190, 0}, 0).empty());      // stray success
  CHECK_EQ(down.items().size(), std::size_t{1});
  CHECK_EQ(requested(down.on_message(item_reply(items, 1), 0)), 2);
  CHECK_EQ(acked(down.on_message(item_reply(items, 2), 0)), 0);
  CHECK(down.items() == items);
}

TEST(downloader_ignores_an_item_past_the_count) {
  MissionDownloader down(1, 1);
  (void)down.start(0);
  (void)down.on_message(MissionCount{1, 255, 190}, 0);
  MissionItemInt past;
  past.seq = 1;
  CHECK(down.on_message(past, 0).empty());
  CHECK(down.items().empty());
}

TEST(downloader_times_out_waiting_for_the_count) {
  MissionDownloader down(1, 1);
  (void)down.start(0);
  std::uint64_t t = 0;
  for (int i = 0; i < MissionDownloader::kMaxRetries; ++i) {
    t += MissionDownloader::kRetryUs;
    const auto retry = down.poll(t);
    CHECK_EQ(retry.size(), std::size_t{1});
    CHECK(std::holds_alternative<MissionRequestList>(retry.at(0)));
  }
  CHECK(down.poll(t + MissionDownloader::kRetryUs).empty());
  CHECK(down.state() == MissionDownloader::State::Failed);
  CHECK(down.error().find("timed out") != std::string::npos);
}

TEST(downloader_bounds_retries_despite_unwanted_items) {
  const auto items = three_items();
  MissionDownloader down(1, 1);
  (void)down.start(0);
  (void)down.on_message(MissionCount{3, 255, 190}, 0);
  std::uint64_t t = 0;
  int retries = 0;
  while (down.active() && t < 60'000'000) {
    t += MissionDownloader::kRetryUs;
    (void)down.on_message(item_reply(items, 2), t);  // never the one requested
    retries += requested(down.poll(t)) == 0 ? 1 : 0;
  }
  CHECK_EQ(retries, MissionDownloader::kMaxRetries);
  CHECK(down.state() == MissionDownloader::State::Failed);
}

TEST(downloader_rejects_an_oversized_mission) {
  MissionDownloader down(1, 1);
  (void)down.start(0);
  const auto count = static_cast<std::uint16_t>(kMaxMissionItems + 1);
  CHECK_EQ(acked(down.on_message(MissionCount{count, 255, 190}, 0)), 4);
  CHECK(down.state() == MissionDownloader::State::Failed);
}

TEST(downloader_fails_on_refusal_and_on_a_changed_mission) {
  MissionDownloader refused(1, 1);
  (void)refused.start(0);
  CHECK(refused.on_message(MissionAck{255, 190, 1}, 0).empty());
  CHECK(refused.state() == MissionDownloader::State::Failed);

  MissionDownloader changed(1, 1);
  (void)changed.start(0);
  (void)changed.on_message(MissionCount{3, 255, 190}, 0);
  CHECK(changed.on_message(MissionCount{2, 255, 190}, 0).empty());
  CHECK(changed.state() == MissionDownloader::State::Failed);
  CHECK_EQ(changed.start(5).size(), std::size_t{1});  // can be restarted
  CHECK(changed.error().empty());
}

TEST(format_restores_every_supported_item) {
  const auto items = parse(
      "takeoff 12.34\n"
      "waypoint -47.3977421 0.0000001 20.1 2.5\n"
      "waypoint 90 -180 10000\n"
      "land 47.4 -8.5\nland\nrtl\n");
  CHECK(parse(format_mission(items)) == items);
  CHECK(format_mission({}).empty());
}

TEST(format_refuses_items_the_file_cannot_hold) {
  auto unknown = three_items();
  unknown[1].command = 17;
  CHECK_THROWS(format_mission(unknown));
  auto yaw = three_items();
  yaw[1].param4 = 90.0F;
  CHECK_THROWS(format_mission(yaw));
  auto frame = three_items();
  frame[1].frame = 0;
  CHECK_THROWS(format_mission(frame));
  auto low = three_items();
  low[1].z = -5.0F;
  CHECK_THROWS(format_mission(low));
}

TEST(save_keeps_the_existing_file_when_formatting_fails) {
  const std::string path = "/tmp/mavgs_test_save_mission.txt";
  const auto items = three_items();
  save_mission(path, items);
  auto bad = items;
  bad[0].command = 999;
  bool threw = false;
  try {
    save_mission(path, bad);
  } catch (const std::runtime_error&) {
    threw = true;
  }
  CHECK(threw);
  CHECK(load_mission(path) == items);
  std::remove(path.c_str());
}

TEST(mission_difference_names_the_first_mismatch) {
  const auto items = three_items();
  CHECK(!mission_difference(items, items).has_value());

  auto rounded = items;
  rounded[1].x += 1;
  rounded[1].z += 0.005F;
  CHECK(!mission_difference(items, rounded).has_value());

  auto moved = items;
  moved[1].y += 2;
  CHECK_EQ(mission_difference(items, moved).value_or(""), std::string("item 1: longitude differs"));
  auto unset = items;
  unset[0].param4 = std::numeric_limits<float>::quiet_NaN();
  CHECK_EQ(mission_difference(items, unset).value_or(""), std::string("item 0: param4 differs"));
  CHECK(!mission_difference(unset, unset).has_value());
  auto shorter = items;
  shorter.pop_back();
  CHECK(mission_difference(items, shorter).value_or("").find("vehicle has 2") != std::string::npos);
}
