// Whole runs. These check that the parts work together; the real results are in results/.
#include <gtest/gtest.h>

#include "robot_nav/episode.hpp"

using namespace robot_nav;

TEST(Episode, ReachesTheGoalInAKnownGoodRoom) {
  const EpisodeResult r = run_episode(1, {});
  EXPECT_EQ(r.outcome, Outcome::Reached);
  EXPECT_LE(r.goal_distance, 0.30);
  EXPECT_LT(r.max_position_error, 0.30);
}

TEST(Episode, SameSeedGivesSameRun) {
  const EpisodeResult a = run_episode(2, {});
  const EpisodeResult b = run_episode(2, {});
  EXPECT_DOUBLE_EQ(a.seconds, b.seconds);
  EXPECT_DOUBLE_EQ(a.driven, b.driven);
}

TEST(Episode, ReportsATimeout) {
  EpisodeConfig config;
  config.max_seconds = 1.0;
  EXPECT_EQ(run_episode(1, config).outcome, Outcome::Timeout);
}
