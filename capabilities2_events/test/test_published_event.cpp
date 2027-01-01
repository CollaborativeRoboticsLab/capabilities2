#include <gtest/gtest.h>

#include <capabilities2_events/published_event.hpp>
#include <capabilities2_events/event_parameters.hpp>

namespace
{

capabilities2_msgs::msg::Capability makeCapability(const std::string& capability, const std::string& provider,
                                                   const std::string& instance_id = "")
{
  capabilities2_msgs::msg::Capability value;
  value.capability = capability;
  value.provider = provider;
  value.instance_id = instance_id;
  return value;
}

}  // namespace

TEST(EventParametersTest, RejectsUnsupportedAndEmptyScalarValues)
{
  using capabilities2_events::options_exception;
  using capabilities2_events::OptionType;
  using capabilities2_events::Parameter;

  Parameter option;
  EXPECT_THROW(option.get_value(), options_exception);
  option.type = static_cast<OptionType>(255);
  EXPECT_THROW(option.get_value(), options_exception);
  for (const auto type : { OptionType::BOOL, OptionType::DOUBLE, OptionType::INT, OptionType::STRING })
  {
    option.type = type;
    EXPECT_THROW(option.get_value(), options_exception);
  }
  option.type = OptionType::VECTOR_STRING;
  EXPECT_TRUE(std::any_cast<std::vector<std::string>>(option.get_value()).empty());
  option.type = OptionType::INT;
  option.value = { "42" };
  EXPECT_EQ(std::any_cast<int>(option.get_value()), 42);
}

TEST(EventParametersTest, ReportsMalformedValuesAndPreservesMissingDefaults)
{
  capabilities2_events::EventParameters parameters;
  EXPECT_EQ(std::any_cast<int>(parameters.get_value("missing", 7)), 7);
  capabilities2_events::Parameter malformed;
  malformed.key = "count";
  malformed.type = capabilities2_events::OptionType::INT;
  parameters.options.push_back(malformed);
  EXPECT_THROW(parameters.get_value("count", 7), capabilities2_events::options_exception);
}

TEST(PublishedEventTest, ReturnsOnlyNewEventsDuringNormalPolling)
{
  capabilities2_events::PublishedEvent publisher({}, 5);
  const auto source = makeCapability("nav/MoveBase", "move_base_provider", "instance-1");

  publisher.publish_observed_event("plan-1", capabilities2_msgs::msg::CapabilityEventCode::TRIGGERED, source,
                                   "instance-1");
  publisher.publish_observed_event("plan-1", capabilities2_msgs::msg::CapabilityEventCode::SUCCEEDED, source,
                                   "instance-1");

  const auto initial_snapshot = publisher.get_event_snapshot(0, 10);
  ASSERT_EQ(initial_snapshot.events.size(), 2U);
  EXPECT_EQ(initial_snapshot.oldest_sequence, 1U);
  EXPECT_EQ(initial_snapshot.latest_sequence, 2U);
  EXPECT_FALSE(initial_snapshot.truncated);
  EXPECT_EQ(initial_snapshot.events.front().event.code.code, capabilities2_msgs::msg::CapabilityEventCode::TRIGGERED);
  EXPECT_EQ(initial_snapshot.events.back().event.code.code, capabilities2_msgs::msg::CapabilityEventCode::SUCCEEDED);

  const auto delta_snapshot = publisher.get_event_snapshot(1, 10);
  ASSERT_EQ(delta_snapshot.events.size(), 1U);
  EXPECT_EQ(delta_snapshot.oldest_sequence, 1U);
  EXPECT_EQ(delta_snapshot.latest_sequence, 2U);
  EXPECT_FALSE(delta_snapshot.truncated);
  EXPECT_EQ(delta_snapshot.events.front().event.code.code, capabilities2_msgs::msg::CapabilityEventCode::SUCCEEDED);
}

TEST(PublishedEventTest, ReportsTruncationWhenCallerFallsBehindRingBuffer)
{
  capabilities2_events::PublishedEvent publisher({}, 3);
  const auto source = makeCapability("nav/MoveBase", "move_base_provider", "instance-1");

  publisher.publish_observed_event("plan-1", capabilities2_msgs::msg::CapabilityEventCode::TRIGGERED, source,
                                   "instance-1");
  publisher.publish_observed_event("plan-1", capabilities2_msgs::msg::CapabilityEventCode::STARTED, source,
                                   "instance-1");
  publisher.publish_observed_event("plan-1", capabilities2_msgs::msg::CapabilityEventCode::CONNECTED, source,
                                   "instance-1");
  publisher.publish_observed_event("plan-1", capabilities2_msgs::msg::CapabilityEventCode::SUCCEEDED, source,
                                   "instance-1");
  publisher.publish_observed_event("plan-1", capabilities2_msgs::msg::CapabilityEventCode::STOPPED, source,
                                   "instance-1");

  const auto snapshot = publisher.get_event_snapshot(1, 10);
  ASSERT_EQ(snapshot.events.size(), 3U);
  EXPECT_EQ(snapshot.oldest_sequence, 3U);
  EXPECT_EQ(snapshot.latest_sequence, 5U);
  EXPECT_TRUE(snapshot.truncated);
  EXPECT_EQ(snapshot.events.front().event.code.code, capabilities2_msgs::msg::CapabilityEventCode::CONNECTED);
  EXPECT_EQ(snapshot.events.back().event.code.code, capabilities2_msgs::msg::CapabilityEventCode::STOPPED);
}