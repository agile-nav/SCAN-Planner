// ============================================================================
// 文件：include/maze_utils.h
//
// 【这个文件是干什么的】
//   Eigen::MatrixXi 的行列容易在递归分割里传反：maze2D 以前写成
//   recursiveDivision(0, maze.cols()-1, 0, maze.rows()-1, maze)，
//   函数内部却把第一个参数当行使用。非方形地图会直接越界写。
//   这里把“行上界/列上界”显式命名，避免再次把 rows/cols 传反。
// ============================================================================
#ifndef MOCKAMAP_MAZE_UTILS_H
#define MOCKAMAP_MAZE_UTILS_H

#include <Eigen/Core>

namespace mocka
{
struct MazeBounds
{
  int max_row;
  int max_col;
};

inline MazeBounds mazeBounds(const Eigen::MatrixXi &maze)
{
  return MazeBounds{static_cast<int>(maze.rows()) - 1,
                    static_cast<int>(maze.cols()) - 1};
}
}  // namespace mocka

#endif  // MOCKAMAP_MAZE_UTILS_H
