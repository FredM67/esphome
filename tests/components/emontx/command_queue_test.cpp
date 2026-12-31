#include <gtest/gtest.h>

#include <cstddef>
#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

#include "esphome/components/emontx/command_queue.h"

namespace esphome::emontx::testing {

namespace {

// Every command the collector gives for these bytes
std::vector<std::string> collect(VisitorLineCollector &collector, std::string_view data) {
  std::vector<std::string> commands;
  for (char byte : data) {
    const char *command = collector.feed(static_cast<uint8_t>(byte));
    if (command != nullptr)
      commands.emplace_back(command);
  }
  return commands;
}

// The queued texts, oldest first; empties the queue
std::vector<std::string> drain(CommandQueue &queue) {
  std::vector<std::string> commands;
  while (!queue.empty()) {
    commands.emplace_back(queue.front()->text);
    queue.pop();
  }
  return commands;
}

using Commands = std::vector<std::string>;

}  // namespace

TEST(VisitorLineCollector, LfCrAndCrLfEachEndOneLine) {
  VisitorLineCollector collector;
  EXPECT_EQ(collect(collector, "v\n"), Commands{"v"});
  EXPECT_EQ(collect(collector, "v\r"), Commands{"v"});
  EXPECT_EQ(collect(collector, "v\r\n"), Commands{"v"});
}

TEST(VisitorLineCollector, CommandInTwoPieces) {
  VisitorLineCollector collector;
  EXPECT_EQ(collect(collector, "e"), Commands{});
  EXPECT_EQ(collect(collector, "1\n"), Commands{"e1"});
}

TEST(VisitorLineCollector, EmptyLinesGiveNothing) {
  VisitorLineCollector collector;
  EXPECT_EQ(collect(collector, "\n\r\n\r"), Commands{});
}

TEST(VisitorLineCollector, TooLongLineDroppedToItsEnd) {
  VisitorLineCollector collector;
  EXPECT_EQ(collect(collector, std::string(COMMAND_MAX_LENGTH + 1, 'a') + "e\n"), Commands{});
  EXPECT_EQ(collect(collector, "v\n"), Commands{"v"});
}

TEST(VisitorLineCollector, LongestCommandIsKept) {
  VisitorLineCollector collector;
  const std::string command(63, 'a');
  EXPECT_EQ(collect(collector, command + "\n"), Commands{command});
}

TEST(VisitorLineCollector, LineWithAControlByteIsDropped) {
  VisitorLineCollector collector;
  EXPECT_EQ(collect(collector, "e\bx\n"), Commands{});
  EXPECT_EQ(collect(collector, "caf\xC3\xA9\n"), Commands{});
  EXPECT_EQ(collect(collector, std::string_view("e\0x\n", 4)), Commands{});
  EXPECT_EQ(collect(collector, "e\x1Fx\n"), Commands{});
  EXPECT_EQ(collect(collector, "e\x7Fx\n"), Commands{});
  EXPECT_EQ(collect(collector, "v\n"), Commands{"v"});
  EXPECT_EQ(collect(collector, " ~\n"), Commands{" ~"});  // the first and last printable bytes
}

TEST(VisitorLineCollector, DropSkipsTheTail) {
  VisitorLineCollector collector;
  EXPECT_EQ(collect(collector, "em"), Commands{});
  collector.drop();
  EXPECT_EQ(collect(collector, "onlock\n"), Commands{});
  EXPECT_EQ(collect(collector, "v\n"), Commands{"v"});
}

TEST(VisitorLineCollector, DropAfterALineEndSkipsNothing) {
  VisitorLineCollector collector;
  EXPECT_EQ(collect(collector, "v\n"), Commands{"v"});
  collector.drop();
  EXPECT_EQ(collect(collector, "e\n"), Commands{"e"});
  EXPECT_EQ(collect(collector, "v\r"), Commands{"v"});
  collector.drop();
  EXPECT_EQ(collect(collector, "e\n"), Commands{"e"});
}

TEST(VisitorLineCollector, ResetSkipsNothing) {
  VisitorLineCollector collector;
  EXPECT_EQ(collect(collector, "e"), Commands{});
  collector.reset();
  EXPECT_EQ(collect(collector, "\n"), Commands{});
  EXPECT_EQ(collect(collector, "v\n"), Commands{"v"});

  // Also when the line before was being skipped, and a drop() before the first byte skips nothing
  EXPECT_EQ(collect(collector, "e\b"), Commands{});
  collector.reset();
  collector.drop();
  EXPECT_EQ(collect(collector, "v\n"), Commands{"v"});
}

TEST(CommandQueue, KeepsOrder) {
  CommandQueue queue;
  EXPECT_TRUE(queue.empty());
  EXPECT_EQ(queue.front(), nullptr);
  ASSERT_TRUE(queue.push("a", false));
  ASSERT_TRUE(queue.push("b", true));
  EXPECT_FALSE(queue.empty());
  ASSERT_NE(queue.front(), nullptr);
  EXPECT_STREQ(queue.front()->text, "a");
  EXPECT_FALSE(queue.front()->from_visitor);
  queue.pop();
  ASSERT_NE(queue.front(), nullptr);
  EXPECT_STREQ(queue.front()->text, "b");
  EXPECT_TRUE(queue.front()->from_visitor);
  queue.pop();
  EXPECT_TRUE(queue.empty());
}

TEST(CommandQueue, RefusesWhenFull) {
  CommandQueue queue;
  Commands expected;
  for (size_t i = 0; i < COMMAND_QUEUE_DEPTH; i++) {
    expected.push_back("c" + std::string(1, static_cast<char>('0' + i)));
    ASSERT_TRUE(queue.push(expected.back().c_str(), false));
  }
  EXPECT_EQ(expected.size(), 8u);
  EXPECT_FALSE(queue.push("late", false));
  EXPECT_EQ(drain(queue), expected);
}

TEST(CommandQueue, RefusesTooLongAndEmpty) {
  CommandQueue queue;
  EXPECT_FALSE(queue.push(std::string(64, 'a').c_str(), false));
  EXPECT_FALSE(queue.push("", false));
  EXPECT_TRUE(queue.empty());
  const std::string longest(63, 'a');
  EXPECT_TRUE(queue.push(longest.c_str(), false));
  EXPECT_EQ(drain(queue), Commands{longest});
}

TEST(CommandQueue, PushRefusesALineEndInside) {
  CommandQueue queue;
  EXPECT_FALSE(queue.push("e\ny", false));
  EXPECT_FALSE(queue.push("e\ry", false));
  EXPECT_FALSE(queue.push("e\x7F", false));
  EXPECT_FALSE(queue.push("caf\xC3\xA9", false));
  EXPECT_TRUE(queue.empty());
}

TEST(CommandQueue, DropVisitorCommandsKeepsTheOthers) {
  CommandQueue queue;
  // Start away from the beginning of the storage, so the four commands wrap around its end
  for (size_t i = 0; i < COMMAND_QUEUE_DEPTH - 2; i++) {
    ASSERT_TRUE(queue.push("x", false));
    queue.pop();
  }
  ASSERT_TRUE(queue.push("yaml1", false));
  ASSERT_TRUE(queue.push("visitor1", true));
  ASSERT_TRUE(queue.push("yaml2", false));
  ASSERT_TRUE(queue.push("visitor2", true));
  queue.drop_visitor_commands();
  EXPECT_EQ(drain(queue), (Commands{"yaml1", "yaml2"}));
}

TEST(CommandQueue, ClearReportsTheCount) {
  CommandQueue queue;
  EXPECT_EQ(queue.clear(), 0u);
  ASSERT_TRUE(queue.push("a", false));
  ASSERT_TRUE(queue.push("b", true));
  EXPECT_EQ(queue.clear(), 2u);
  EXPECT_TRUE(queue.empty());
  EXPECT_EQ(queue.front(), nullptr);
}

}  // namespace esphome::emontx::testing
