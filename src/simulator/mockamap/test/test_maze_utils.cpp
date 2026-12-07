// 非方形迷宫的边界回归：行上界必须来自 rows，列上界必须来自 cols。
#include <gtest/gtest.h>
#include <Eigen/Core>
#include <maze_utils.h>

TEST(MazeBounds, UsesRowsForRowBoundAndColsForColBound)
{
  Eigen::MatrixXi non_square(2, 5);
  non_square.setZero();
  const auto bounds = mocka::mazeBounds(non_square);
  EXPECT_EQ(bounds.max_row, 1);
  EXPECT_EQ(bounds.max_col, 4);

  Eigen::MatrixXi square(4, 4);
  square.setZero();
  EXPECT_EQ(mocka::mazeBounds(square).max_row, 3);
  EXPECT_EQ(mocka::mazeBounds(square).max_col, 3);
}
