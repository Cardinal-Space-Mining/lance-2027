// Cardinal Space Mining Club, LANCE 2027. MIT license.

#include <gtest/gtest.h>

#include "common/log.hpp"
#include "common/params.hpp"
#include "common/profile.hpp"


namespace lance
{

TEST(Params, WrongValuesAreRefusedNotBent)
{
    double speed_mps = 0.28;
    ParamSet set;
    set.add("max_speed_mps", speed_mps, 0.05, 0.6, "");
    EXPECT_EQ(set.set("max_speed_mps", "0.4"), "");
    EXPECT_DOUBLE_EQ(speed_mps, 0.4);

    EXPECT_NE(set.set("max_speed_mps", "28"), "");
    EXPECT_NE(set.set("max_speed_mps", "fast"), "");
    EXPECT_NE(set.set("max_sped_mps", "0.4"), "");
    EXPECT_DOUBLE_EQ(speed_mps, 0.4);
}

TEST(Log, LevelsCanBeSetPerModule)
{
    log::setLevels("warn,odometry=debug");
    EXPECT_TRUE(log::isEnabled(log::Level::Debug, "odometry"));
    EXPECT_FALSE(log::isEnabled(log::Level::Info, "link"));
    log::setLevels("info");
    EXPECT_FALSE(log::isEnabled(log::Level::Debug, "odometry"));
}

TEST(Profile, CountsOnlyWhileSwitchedOn)
{
    const auto work = []() { PROFILE_SCOPE("test/work"); };
    work();
    EXPECT_TRUE(profile::takeSummary().empty());
    profile::is_enabled = true;
    work();
    work();
    const auto summary = profile::takeSummary();
    profile::is_enabled = false;
    ASSERT_EQ(summary.size(), 1u);
    EXPECT_EQ(summary[0].num_calls, 2u);
}

}  // namespace lance
