// 深度投影容量回归：大分辨率必须按实际图像扩容，不能再用固定 640x480。
#include <gtest/gtest.h>
#include <cstdint>
#include <cstring>
#include <limits>
#include <vector>
#include <plan_env/depth_projection_utils.h>

TEST(DepthProjectionCapacity, GrowsWithActualImageSize)
{
  const std::size_t legacy = 640u * 480u / 2u / 2u;
  EXPECT_GE(scan_planner::depthProjectionCapacity(640, 480, 2), legacy);
  EXPECT_GT(scan_planner::depthProjectionCapacity(848, 480, 2), legacy);
  EXPECT_GT(scan_planner::depthProjectionCapacity(1280, 720, 2), legacy);
}

TEST(DepthProjectionCapacity, InvalidInputsReturnZero)
{
  EXPECT_EQ(scan_planner::depthProjectionCapacity(0, 480, 2), 0u);
  EXPECT_EQ(scan_planner::depthProjectionCapacity(640, -1, 2), 0u);
  EXPECT_EQ(scan_planner::depthProjectionCapacity(640, 480, 0), 0u);
}

TEST(DepthPixelAction, ZeroDepthIsUnknownNotFree)
{
  using scan_planner::DepthPixelAction;
  EXPECT_EQ(scan_planner::classifyDepthPixel(0, 0.0, 0.1, 5.0), DepthPixelAction::IgnoreUnknown);
  // 真实回波小于近距阈值 → 也忽略
  EXPECT_EQ(scan_planner::classifyDepthPixel(1, 0.05, 0.1, 5.0), DepthPixelAction::IgnoreUnknown);
  // 超过远距阈值 → 按最大射程空闲处理
  EXPECT_EQ(scan_planner::classifyDepthPixel(600, 6.0, 0.1, 5.0), DepthPixelAction::FreeAtMaxRange);
  EXPECT_EQ(scan_planner::classifyDepthPixel(100, 1.0, 0.1, 5.0), DepthPixelAction::Measured);
}

// ---------------------------------------------------------------------------
// decodeDepthImage：cv_bridge + cv::Mat 的替代实现。
//   锁三件事：行填充被丢掉、32FC1 的米→整数单位换算、异常输入整帧丢弃。
//   （这层原来是 OpenCV 在黑盒里做的，换了实现就必须有测试兜住等价性。）
// ---------------------------------------------------------------------------
TEST(DecodeDepthImage, Uint16RowsArePackedIgnoringPadding)
{
  // 2x2 图像，step=6（每行 4 字节有效数据 + 2 字节行填充）
  const uint32_t width = 2, height = 2, step = 6;
  // 填充字节全设成 0xAB：若实现误把填充当数据读，值会立刻露馅
  std::vector<uint8_t> data(static_cast<std::size_t>(step) * height, 0xAB);
  const uint16_t rows[2][2] = {{100, 200}, {300, 400}};
  for (uint32_t v = 0; v < height; ++v)
    std::memcpy(data.data() + static_cast<std::size_t>(v) * step, rows[v], 4);

  std::vector<uint16_t> out;
  ASSERT_TRUE(scan_planner::decodeDepthImage("16UC1", data.data(), data.size(),
                                             width, height, step, 1000.0, out));
  ASSERT_EQ(out.size(), 4u);
  EXPECT_EQ(out[0], 100);
  EXPECT_EQ(out[1], 200);
  EXPECT_EQ(out[2], 300);
  EXPECT_EQ(out[3], 400);

  // 16UC1 不做 scale：scale 给非法值也应能解出同样的结果
  std::vector<uint16_t> out2;
  EXPECT_TRUE(scan_planner::decodeDepthImage("16UC1", data.data(), data.size(),
                                             width, height, step, -1.0, out2));
  EXPECT_EQ(out2, out);
}

TEST(DecodeDepthImage, Float32MetresAreScaledAndSaturated)
{
  const uint32_t width = 3, height = 1, step = 12;
  const float metres[3] = {1.5f, 0.0f, 80.0f};  // 80 m × 1000 超过 uint16 上限 → 饱和
  std::vector<uint8_t> data(step, 0);
  std::memcpy(data.data(), metres, sizeof(metres));

  std::vector<uint16_t> out;
  ASSERT_TRUE(scan_planner::decodeDepthImage("32FC1", data.data(), data.size(),
                                             width, height, step, 1000.0, out));
  ASSERT_EQ(out.size(), 3u);
  EXPECT_EQ(out[0], 1500);
  EXPECT_EQ(out[1], 0);
  EXPECT_EQ(out[2], 65535);
}

TEST(DecodeDepthImage, NanIsTreatedAsUnknown)
{
  const uint32_t width = 1, height = 1, step = 4;
  const float nan_value = std::numeric_limits<float>::quiet_NaN();
  std::vector<uint8_t> data(step, 0);
  std::memcpy(data.data(), &nan_value, sizeof(nan_value));

  std::vector<uint16_t> out;
  ASSERT_TRUE(scan_planner::decodeDepthImage("32FC1", data.data(), data.size(),
                                             width, height, step, 1000.0, out));
  // NaN 记 0 = "无回波/未知"，绝不能被当成"前方空闲"
  ASSERT_EQ(out.size(), 1u);
  EXPECT_EQ(out[0], 0);
}

TEST(DecodeDepthImage, RejectsUnsupportedOrTruncatedInput)
{
  const std::vector<uint8_t> bytes(16, 0);
  std::vector<uint16_t> out;

  // 编码不支持（8UC1/rgb8 等按 2 字节读会越界，必须拒绝）
  EXPECT_FALSE(scan_planner::decodeDepthImage("rgb8", bytes.data(), bytes.size(),
                                              2, 2, 4, 1000.0, out));
  // 尺寸为 0
  EXPECT_FALSE(scan_planner::decodeDepthImage("16UC1", bytes.data(), bytes.size(),
                                              0, 2, 4, 1000.0, out));
  // step 小于一行所需字节（width*2 = 8 > step 4）
  EXPECT_FALSE(scan_planner::decodeDepthImage("16UC1", bytes.data(), bytes.size(),
                                              4, 2, 4, 1000.0, out));
  // 数据长度不足 step*height（需要 8，只给 7）
  EXPECT_FALSE(scan_planner::decodeDepthImage("16UC1", bytes.data(), 7,
                                              2, 2, 4, 1000.0, out));
  // 空指针
  EXPECT_FALSE(scan_planner::decodeDepthImage("16UC1", nullptr, 0,
                                              2, 2, 4, 1000.0, out));
  // 32FC1 的 scale 非法 → 无法换算成整数单位
  EXPECT_FALSE(scan_planner::decodeDepthImage("32FC1", bytes.data(), bytes.size(),
                                              2, 2, 8, 0.0, out));
  // 任何一次失败都必须把输出清空，避免调用方误用上一帧的残留数据
  EXPECT_TRUE(out.empty());
}
