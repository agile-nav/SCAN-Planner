// Avia pattern 边界回归：偏移行越界时不能写矩阵。
#include <gtest/gtest.h>
#include <pattern_utils.h>

TEST(PatternUtils, ClipsOutOfBoundsRowsAndColumns)
{
  Eigen::MatrixXf pattern = Eigen::MatrixXf::Zero(3, 4);
  scan_planner::setPatternPoint(pattern, 0, 0);
  scan_planner::setPatternPoint(pattern, 2, 3);
  scan_planner::setPatternPoint(pattern, -1, 0);
  scan_planner::setPatternPoint(pattern, 0, -1);
  scan_planner::setPatternPoint(pattern, 3, 0);
  scan_planner::setPatternPoint(pattern, 0, 4);

  EXPECT_EQ(pattern(0, 0), 2.0f);
  EXPECT_EQ(pattern(2, 3), 2.0f);
  float sum = pattern.sum();
  EXPECT_EQ(sum, 4.0f);  // 只有两个合法点
}
