#include <gtest/gtest.h>

#include <cstdint>

#include "esphome/components/emontx/command_sender.h"
#include "esphome/components/emontx/emontx.h"

#ifdef USE_EMONTX_SHARED_UART

namespace esphome::emontx::testing {

namespace {

using Sent = CommandSender::Sent;

// Polls once and checks both what kind of line came out and its text
void expect_sent(CommandSender &sender, uint32_t now, Sent sent, const char *text, const char *own = nullptr,
                 bool line_feed_first = false, bool hold_queue = false) {
  SCOPED_TRACE(::testing::Message() << "now " << now);
  const char *line = nullptr;
  ASSERT_EQ(sender.poll(now, own, line_feed_first, hold_queue, line), sent);
  if (sent != Sent::NOTHING) {
    ASSERT_NE(line, nullptr);
    EXPECT_STREQ(line, text);
  }
}

void expect_nothing(CommandSender &sender, uint32_t now, const char *own = nullptr) {
  expect_sent(sender, now, Sent::NOTHING, nullptr, own);
}

void check_gap(uint32_t start) {
  CommandSender sender;
  ASSERT_TRUE(sender.push("a", false));
  ASSERT_TRUE(sender.push("b", false));
  expect_sent(sender, start, Sent::QUEUED, "a");
  EXPECT_EQ(sender.gap_left(start + 269), 1u);
  expect_nothing(sender, start + 269);
  expect_sent(sender, start + 270, Sent::QUEUED, "b");
}

void check_quiet(uint32_t start) {
  CommandSender sender;
  EXPECT_TRUE(sender.visitor_quiet(start));
  ASSERT_TRUE(sender.push("e", true));
  expect_sent(sender, start, Sent::QUEUED, "e");
  EXPECT_FALSE(sender.visitor_quiet(start));
  EXPECT_FALSE(sender.visitor_quiet(start + 4999));
  EXPECT_TRUE(sender.visitor_quiet(start + 5000));
}

void check_question(uint32_t start) {
  {
    CommandSender sender;
    ASSERT_TRUE(sender.push("e", true));
    expect_sent(sender, start, Sent::QUEUED, "e");
    EXPECT_TRUE(sender.question_may_be_open(start + 31999));
    EXPECT_FALSE(sender.question_may_be_open(start + 32000));
    ASSERT_TRUE(sender.push("y1", false));
    expect_sent(sender, start + 32000, Sent::QUEUED, "y1");
  }
  {
    CommandSender sender;
    ASSERT_TRUE(sender.push("e", true));
    expect_sent(sender, start, Sent::QUEUED, "e");
    ASSERT_TRUE(sender.push("y1", false));
    expect_sent(sender, start + 31999, Sent::PREFIX, "#");
  }
}

void check_yaml_question(uint32_t start) {
  {
    CommandSender sender;
    ASSERT_TRUE(sender.push("z", false));
    expect_sent(sender, start, Sent::QUEUED, "z");
    EXPECT_TRUE(sender.question_may_be_open(start + 31999));
    EXPECT_FALSE(sender.question_may_be_open(start + 32000));
    ASSERT_TRUE(sender.push("y", true));
    expect_sent(sender, start + 32000, Sent::QUEUED, "y");
  }
  {
    CommandSender sender;
    ASSERT_TRUE(sender.push("z", false));
    expect_sent(sender, start, Sent::QUEUED, "z");
    ASSERT_TRUE(sender.push("y", true));
    expect_sent(sender, start + 31999, Sent::PREFIX, "#");
  }
}

}  // namespace

TEST(CommandSender, NothingToSend) {
  CommandSender sender;
  expect_nothing(sender, 0);
  expect_nothing(sender, 1000);
  EXPECT_FALSE(sender.question_may_be_open(1000));
}

TEST(CommandSender, QueuedCommandsGoAGapApart) { check_gap(0); }

TEST(CommandSender, OwnWorkGoesBeforeTheQueue) {
  CommandSender sender;
  ASSERT_TRUE(sender.push("a", false));
  expect_sent(sender, 0, Sent::OWN, "v", "v");
  expect_sent(sender, 270, Sent::QUEUED, "a");
}

TEST(CommandSender, LineFeedThenOwnCommandUnsplit) {
  CommandSender sender;
  ASSERT_TRUE(sender.push("a", false));
  expect_sent(sender, 0, Sent::PREFIX, "", "v", true);
  expect_nothing(sender, 269);
  expect_sent(sender, 270, Sent::OWN, "v");
  expect_sent(sender, 540, Sent::QUEUED, "a");
}

TEST(CommandSender, NoCancelLineBeforeTheFirstCommand) {
  CommandSender sender;
  expect_sent(sender, 0, Sent::OWN, "v", "v");
  expect_sent(sender, 270, Sent::OWN, "v", "v");
  EXPECT_FALSE(sender.question_may_be_open(270));
  ASSERT_TRUE(sender.push("a", false));
  expect_sent(sender, 540, Sent::QUEUED, "a");
  EXPECT_TRUE(sender.question_may_be_open(540));
}

TEST(CommandSender, CancelLineBeforeOwnAfterAVisitorCommand) {
  CommandSender sender;
  ASSERT_TRUE(sender.push("e", true));
  expect_sent(sender, 0, Sent::QUEUED, "e");
  expect_sent(sender, 1000, Sent::PREFIX, "#", "v", true);
  EXPECT_FALSE(sender.question_may_be_open(1000));
  // The cancel line already ended any pending input, so no line feed follows
  expect_sent(sender, 1270, Sent::OWN, "v", "v", true);
}

TEST(CommandSender, CancelLineBeforeAYamlCommand) {
  CommandSender sender;
  ASSERT_TRUE(sender.push("e", true));
  expect_sent(sender, 0, Sent::QUEUED, "e");
  ASSERT_TRUE(sender.push("ye1", false));
  expect_sent(sender, 270, Sent::PREFIX, "#");
  expect_sent(sender, 540, Sent::QUEUED, "ye1");
}

TEST(CommandSender, NoCancelLineBetweenAVisitorsCommands) {
  CommandSender sender;
  ASSERT_TRUE(sender.push("e", true));
  ASSERT_TRUE(sender.push("y", true));
  expect_sent(sender, 0, Sent::QUEUED, "e");
  expect_sent(sender, 270, Sent::QUEUED, "y");
}

TEST(CommandSender, CancelLineSentOnce) {
  CommandSender sender;
  ASSERT_TRUE(sender.push("e", true));
  ASSERT_TRUE(sender.push("a", false));
  ASSERT_TRUE(sender.push("b", false));
  expect_sent(sender, 0, Sent::QUEUED, "e");
  expect_sent(sender, 270, Sent::PREFIX, "#");
  expect_sent(sender, 540, Sent::QUEUED, "a");
  expect_sent(sender, 810, Sent::QUEUED, "b");
}

TEST(CommandSender, NoCancelLineAfterTheQuestionTimeout) { check_question(0); }

TEST(CommandSender, VisitorCannotAnswerAYamlQuestion) {
  CommandSender sender;
  ASSERT_TRUE(sender.push("e", true));
  ASSERT_TRUE(sender.push("z", false));
  ASSERT_TRUE(sender.push("y", true));
  expect_sent(sender, 0, Sent::QUEUED, "e");
  expect_sent(sender, 270, Sent::PREFIX, "#");
  expect_sent(sender, 540, Sent::QUEUED, "z");
  expect_sent(sender, 810, Sent::PREFIX, "#");
  expect_sent(sender, 1080, Sent::QUEUED, "y");
}

TEST(CommandSender, YamlFollowUpGetsNoCancelLine) {
  CommandSender sender;
  ASSERT_TRUE(sender.push("z", false));
  expect_sent(sender, 0, Sent::QUEUED, "z");
  // A new client does not change who owns a question of the yaml
  sender.client_changed();
  ASSERT_TRUE(sender.push("y", false));
  expect_sent(sender, 270, Sent::QUEUED, "y");
}

TEST(CommandSender, OwnWorkCancelsAYamlQuestion) {
  CommandSender sender;
  ASSERT_TRUE(sender.push("z", false));
  expect_sent(sender, 0, Sent::QUEUED, "z");
  expect_sent(sender, 1000, Sent::PREFIX, "#", "v");
  expect_sent(sender, 1270, Sent::OWN, "v", "v");
}

TEST(CommandSender, YamlQuestionExpires) { check_yaml_question(0); }

TEST(CommandSender, VisitorQuietIgnoresYamlCommands) {
  CommandSender sender;
  ASSERT_TRUE(sender.push("z", false));
  expect_sent(sender, 0, Sent::QUEUED, "z");
  EXPECT_TRUE(sender.visitor_quiet(0));
  ASSERT_TRUE(sender.push("e", true));
  expect_sent(sender, 270, Sent::PREFIX, "#");
  expect_sent(sender, 540, Sent::QUEUED, "e");
  ASSERT_TRUE(sender.push("a", false));
  expect_sent(sender, 4000, Sent::PREFIX, "#");
  expect_sent(sender, 4270, Sent::QUEUED, "a");
  EXPECT_FALSE(sender.visitor_quiet(5539));
  EXPECT_TRUE(sender.visitor_quiet(5540));
}

TEST(CommandSender, OwnWorkWhileAQueuedCommandIsStaged) {
  CommandSender sender;
  ASSERT_TRUE(sender.push("e", true));
  expect_sent(sender, 0, Sent::QUEUED, "e");
  ASSERT_TRUE(sender.push("a", false));
  expect_sent(sender, 270, Sent::PREFIX, "#");
  expect_sent(sender, 540, Sent::QUEUED, "a", "v");
  expect_sent(sender, 810, Sent::PREFIX, "#", "v");
  expect_sent(sender, 1080, Sent::OWN, "v", "v");
}

TEST(CommandSender, HeldQueueLetsOwnWorkPass) {
  CommandSender sender;
  ASSERT_TRUE(sender.push("a", false));
  expect_sent(sender, 0, Sent::NOTHING, nullptr, nullptr, false, true);
  expect_sent(sender, 0, Sent::PREFIX, "", "v", true, true);
  expect_sent(sender, 270, Sent::OWN, "v", nullptr, false, true);
  expect_sent(sender, 540, Sent::NOTHING, nullptr, nullptr, false, true);
  expect_sent(sender, 540, Sent::QUEUED, "a");
}

TEST(CommandSender, OwnWorkOvertakesAHeldStagedCommand) {
  CommandSender sender;
  ASSERT_TRUE(sender.push("e", true));
  expect_sent(sender, 0, Sent::QUEUED, "e");
  ASSERT_TRUE(sender.push("a", false));
  ASSERT_TRUE(sender.push("b", false));
  expect_sent(sender, 270, Sent::PREFIX, "#");
  expect_sent(sender, 540, Sent::NOTHING, nullptr, nullptr, false, true);
  // The '#' did the work of the line feed too
  expect_sent(sender, 540, Sent::OWN, "v", "v", true, true);
  expect_sent(sender, 809, Sent::NOTHING, nullptr);
  expect_sent(sender, 810, Sent::QUEUED, "a");
  expect_sent(sender, 1080, Sent::QUEUED, "b");
}

TEST(CommandSender, NewClientsFirstCommandIsCancelledFor) {
  CommandSender sender;
  ASSERT_TRUE(sender.push("e", true));
  expect_sent(sender, 0, Sent::QUEUED, "e");
  sender.client_changed();
  EXPECT_TRUE(sender.question_may_be_open(1000));
  ASSERT_TRUE(sender.push("ye1", true));
  expect_sent(sender, 1000, Sent::PREFIX, "#");
  expect_sent(sender, 1270, Sent::QUEUED, "ye1");
  ASSERT_TRUE(sender.push("y", true));
  expect_sent(sender, 1540, Sent::QUEUED, "y");
}

TEST(CommandSender, NewClientCannotAnswerAYamlQuestion) {
  CommandSender sender;
  ASSERT_TRUE(sender.push("z", false));
  expect_sent(sender, 0, Sent::QUEUED, "z");
  sender.client_changed();
  ASSERT_TRUE(sender.push("y", true));
  expect_sent(sender, 270, Sent::PREFIX, "#");
  expect_sent(sender, 540, Sent::QUEUED, "y");
}

TEST(CommandSender, ClientChangeDropsVisitorCommandsOnly) {
  CommandSender sender;
  ASSERT_TRUE(sender.push("v1", true));
  ASSERT_TRUE(sender.push("yaml1", false));
  ASSERT_TRUE(sender.push("v2", true));
  ASSERT_TRUE(sender.push("yaml2", false));
  sender.client_changed();
  expect_sent(sender, 0, Sent::QUEUED, "yaml1");
  expect_sent(sender, 270, Sent::QUEUED, "yaml2");
  expect_nothing(sender, 540);

  // A visitor command staged behind a cancel line is dropped too
  ASSERT_TRUE(sender.push("e", true));
  expect_sent(sender, 540, Sent::PREFIX, "#");  // the yaml's question
  expect_sent(sender, 810, Sent::QUEUED, "e");
  sender.client_changed();
  ASSERT_TRUE(sender.push("old", true));
  expect_sent(sender, 1080, Sent::PREFIX, "#");
  sender.client_changed();
  expect_nothing(sender, 1350);

  // A staged yaml command stays
  ASSERT_TRUE(sender.push("e", true));
  expect_sent(sender, 1620, Sent::QUEUED, "e");
  ASSERT_TRUE(sender.push("yaml3", false));
  expect_sent(sender, 1890, Sent::PREFIX, "#");
  sender.client_changed();
  expect_sent(sender, 2160, Sent::QUEUED, "yaml3");
}

TEST(CommandSender, StagedVisitorCommandCountsWhenItIsSent) {
  CommandSender sender;
  ASSERT_TRUE(sender.push("e", true));
  expect_sent(sender, 0, Sent::QUEUED, "e");
  sender.client_changed();
  ASSERT_TRUE(sender.push("ye1", true));
  expect_sent(sender, 1000, Sent::PREFIX, "#");
  expect_sent(sender, 7000, Sent::QUEUED, "ye1");
  EXPECT_FALSE(sender.visitor_quiet(11999));
  EXPECT_TRUE(sender.visitor_quiet(12000));
  EXPECT_TRUE(sender.question_may_be_open(38999));
  EXPECT_FALSE(sender.question_may_be_open(39000));
}

TEST(CommandSender, ClearDropsAStagedCommand) {
  CommandSender sender;
  expect_sent(sender, 0, Sent::PREFIX, "", "v", true);
  ASSERT_TRUE(sender.push("a", false));
  ASSERT_TRUE(sender.push("b", false));
  EXPECT_EQ(sender.clear(), 2u);
  EXPECT_EQ(sender.gap_left(0), 270u);
  expect_nothing(sender, 270);

  // The question stays open across clear()
  ASSERT_TRUE(sender.push("e", true));
  expect_sent(sender, 540, Sent::QUEUED, "e");
  ASSERT_TRUE(sender.push("yaml", false));
  expect_sent(sender, 810, Sent::PREFIX, "#");
  EXPECT_EQ(sender.clear(), 1u);  // the staged command
  expect_nothing(sender, 1080);
  ASSERT_TRUE(sender.push("e", true));
  expect_sent(sender, 1350, Sent::QUEUED, "e");
  EXPECT_EQ(sender.clear(), 0u);
  EXPECT_TRUE(sender.question_may_be_open(1350));
}

TEST(CommandSender, TakeQueuedReturnsAStagedCommandFirst) {
  CommandSender sender;
  EXPECT_EQ(sender.take_queued(), nullptr);
  ASSERT_TRUE(sender.push("e", true));
  expect_sent(sender, 0, Sent::QUEUED, "e");
  ASSERT_TRUE(sender.push("a", false));
  ASSERT_TRUE(sender.push("b", true));
  expect_sent(sender, 270, Sent::PREFIX, "#");  // "a" is staged
  EXPECT_STREQ(sender.take_queued(), "a");
  EXPECT_STREQ(sender.take_queued(), "b");
  EXPECT_EQ(sender.take_queued(), nullptr);
  expect_nothing(sender, 540);

  // The hub's own staged command is not a queued one
  expect_sent(sender, 540, Sent::PREFIX, "", "v", true);
  ASSERT_TRUE(sender.push("c", false));
  EXPECT_STREQ(sender.take_queued(), "c");
  EXPECT_EQ(sender.take_queued(), nullptr);
  expect_sent(sender, 810, Sent::OWN, "v");
}

TEST(CommandSender, TakeVisitorCommandLeavesTheOthers) {
  CommandSender sender;
  QueuedCommand taken;
  EXPECT_FALSE(sender.take_visitor_command(taken));
  ASSERT_TRUE(sender.push("z", false));
  expect_sent(sender, 0, Sent::QUEUED, "z");
  ASSERT_TRUE(sender.push("v1", true));
  ASSERT_TRUE(sender.push("yaml1", false));
  ASSERT_TRUE(sender.push("v2", true));
  expect_sent(sender, 270, Sent::PREFIX, "#");  // "v1" is staged
  ASSERT_TRUE(sender.take_visitor_command(taken));
  EXPECT_STREQ(taken.text, "v1");
  ASSERT_TRUE(sender.take_visitor_command(taken));
  EXPECT_STREQ(taken.text, "v2");
  EXPECT_FALSE(sender.take_visitor_command(taken));
  expect_sent(sender, 540, Sent::QUEUED, "yaml1");

  // A staged yaml command stays, with its text
  ASSERT_TRUE(sender.push("e", true));
  expect_sent(sender, 810, Sent::PREFIX, "#");
  expect_sent(sender, 1080, Sent::QUEUED, "e");
  ASSERT_TRUE(sender.push("yaml2", false));
  ASSERT_TRUE(sender.push("v3", true));
  expect_sent(sender, 1350, Sent::PREFIX, "#");
  ASSERT_TRUE(sender.take_visitor_command(taken));
  EXPECT_STREQ(taken.text, "v3");
  EXPECT_FALSE(sender.take_visitor_command(taken));
  expect_sent(sender, 1620, Sent::QUEUED, "yaml2");
}

TEST(CommandSender, VisitorQuiet) { check_quiet(0); }

TEST(CommandSender, GapLeft) {
  CommandSender sender;
  EXPECT_EQ(sender.gap_left(0), 0u);
  EXPECT_EQ(sender.gap_left(100), 0u);
  ASSERT_TRUE(sender.push("a", false));
  expect_sent(sender, 1000, Sent::QUEUED, "a");
  EXPECT_EQ(sender.gap_left(1000), 270u);
  EXPECT_EQ(sender.gap_left(1100), 170u);
  EXPECT_EQ(sender.gap_left(1269), 1u);
  EXPECT_EQ(sender.gap_left(1270), 0u);
  EXPECT_EQ(sender.gap_left(5000), 0u);
}

TEST(CommandSender, TimesHoldAcrossTheWrap) {
  // 256 ms before the wrap: the gap, the 5 s and the question timeout all end after it
  check_gap(0xFFFFFF00);
  check_quiet(0xFFFFFF00);
  check_question(0xFFFFFF00);
  check_yaml_question(0xFFFFFF00);
  // The gap itself across the wrap
  check_gap(0xFFFFFFFF - 100);

  // A visitor command sent at time 0 counts as sent
  CommandSender sender;
  ASSERT_TRUE(sender.push("e", true));
  expect_sent(sender, 0, Sent::QUEUED, "e");
  EXPECT_FALSE(sender.visitor_quiet(0));
  EXPECT_TRUE(sender.question_may_be_open(0));
}

TEST(CommandSender, ExpiredTimesStayExpiredAWholeTurnLater) {
  CommandSender sender;
  ASSERT_TRUE(sender.push("e", true));
  expect_sent(sender, 0, Sent::QUEUED, "e");
  expect_nothing(sender, 32000);
  // millis() is back at 100, a whole turn after the command
  EXPECT_FALSE(sender.question_may_be_open(100));
  EXPECT_TRUE(sender.visitor_quiet(100));
  EXPECT_EQ(sender.gap_left(100), 0u);

  CommandSender yaml;
  ASSERT_TRUE(yaml.push("z", false));
  expect_sent(yaml, 0, Sent::QUEUED, "z");
  expect_nothing(yaml, 32000);
  EXPECT_FALSE(yaml.question_may_be_open(100));
}

}  // namespace esphome::emontx::testing

#endif  // USE_EMONTX_SHARED_UART
