#include <gtest/gtest.h>

#include <cmath>
#include <vector>

#include <Eigen/Core>

#include "plan_manage/forward_rejoin_utils.h"

using scan_planner::ForwardRejoinSelection;
using scan_planner::blendForwardRejoin;
using scan_planner::forwardRejoinRequiredLookahead;
using scan_planner::selectForwardRejoin;

namespace
{
std::vector<Eigen::Vector3d> straightReference()
{
  std::vector<Eigen::Vector3d> pts;
  for (int i = 0; i <= 10; ++i)
    pts.emplace_back(1.0 + 0.2 * i, 0.0, 0.2);
  return pts;
}
}  // namespace

TEST(ForwardRejoinUtils, RequiredLookaheadUsesLateralOffsetAndMinimum)
{
  const double angle = 30.0 * M_PI / 180.0;
  EXPECT_NEAR(forwardRejoinRequiredLookahead(0.0, 0.1, angle), 0.1, 1e-9);
  EXPECT_NEAR(forwardRejoinRequiredLookahead(0.3, 0.1, angle),
              0.3 / std::tan(angle), 1e-9);
  EXPECT_NEAR(forwardRejoinRequiredLookahead(0.05, 0.1, angle), 0.1, 1e-9);
}

TEST(ForwardRejoinUtils, SelectsFirstReferencePointBeyondRequiredArc)
{
  const auto ref = straightReference();
  ForwardRejoinSelection sel;
  ASSERT_TRUE(selectForwardRejoin(ref, Eigen::Vector3d(1.0, 0.3, 0.2),
                                  0.1, 30.0 * M_PI / 180.0, sel));
  EXPECT_NEAR(sel.lateral_distance, 0.3, 1e-9);
  EXPECT_NEAR(sel.required_lookahead, 0.3 / std::tan(30.0 * M_PI / 180.0), 1e-9);
  EXPECT_EQ(sel.merge_index, 3);
  EXPECT_NEAR(sel.merge_arc_length, 0.6, 1e-9);
}

TEST(ForwardRejoinUtils, LargeLateralOffsetSelectsFartherPoint)
{
  const auto ref = straightReference();
  ForwardRejoinSelection sel;
  ASSERT_TRUE(selectForwardRejoin(ref, Eigen::Vector3d(1.0, 0.6, 0.2),
                                  0.1, 30.0 * M_PI / 180.0, sel));
  EXPECT_GT(sel.required_lookahead, 1.0);
  EXPECT_EQ(sel.merge_index, 6);
  EXPECT_NEAR(sel.merge_arc_length, 1.2, 1e-9);
}

TEST(ForwardRejoinUtils, DoesNotUseLocalTargetAsM)
{
  std::vector<Eigen::Vector3d> ref;
  for (int i = 0; i <= 2; ++i)
    ref.emplace_back(1.0 + 0.2 * i, 0.0, 0.2);
  ForwardRejoinSelection sel;
  EXPECT_FALSE(selectForwardRejoin(ref, Eigen::Vector3d(1.0, 0.3, 0.2),
                                   0.1, 30.0 * M_PI / 180.0, sel));
}

TEST(ForwardRejoinUtils, BlendStartsAtOdomAndRejoinsReferenceAtM)
{
  const auto ref = straightReference();
  const Eigen::Vector3d start(1.0, 0.3, 0.2);
  ForwardRejoinSelection sel;
  ASSERT_TRUE(selectForwardRejoin(ref, start, 0.1, 30.0 * M_PI / 180.0, sel));

  std::vector<Eigen::Vector3d> out;
  ASSERT_TRUE(blendForwardRejoin(ref, start, sel, 2.0, out));
  ASSERT_EQ(out.size(), ref.size());
  EXPECT_NEAR((out.front() - start).norm(), 0.0, 1e-12);

  // B1: u = 0.2 / 0.6, w = (1 - 1/3)^2 = 4/9
  EXPECT_NEAR(out[1].x(), ref[1].x(), 1e-12);
  EXPECT_NEAR(out[1].y(), 0.3 * (4.0 / 9.0), 1e-12);
  // B2: u = 0.4 / 0.6, w = (1 - 2/3)^2 = 1/9
  EXPECT_NEAR(out[2].y(), 0.3 * (1.0 / 9.0), 1e-12);

  // M remains exactly the selected reference point.
  EXPECT_NEAR((out[sel.merge_index] - ref[sel.merge_index]).norm(), 0.0, 1e-12);
  // Tail reference points remain unchanged.
  for (int i = sel.merge_index + 1; i < static_cast<int>(ref.size()); ++i)
    EXPECT_NEAR((out[i] - ref[i]).norm(), 0.0, 1e-12);
}

TEST(ForwardRejoinUtils, BlendRejectsInvalidSelection)
{
  const auto ref = straightReference();
  ForwardRejoinSelection sel;
  sel.merge_index = 0;
  std::vector<Eigen::Vector3d> out;
  EXPECT_FALSE(blendForwardRejoin(ref, Eigen::Vector3d::Zero(), sel, 2.0, out));
}
