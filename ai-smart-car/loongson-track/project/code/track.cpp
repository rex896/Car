#include "track.hpp"

#include <algorithm>  // std::fill_n：连续填充数组

/*
 * ========== 模块：find_right_on_row ==========
 * 作用：在第 y 行右半边，从右往左找白道右外沿。
 * 一行示意：黑底 | 白道 | 黑底
 *                      ^ 找这里（左白右黑）
 * 返回：右边线的 x；找不到返回 -1
 */
static int find_right_on_row(const std::uint8_t* binary, int width, int y)
{
    const std::uint8_t* line = binary + y * width;  // 第 y 行首地址
    const int mid = width / 2;                      // 只扫右半边，少被左边干扰
    const int right_limit = width - 8;              // 躲开屏幕最右 8 像素边框

    // 从右往左扫：路径上像“先黑后进白”，判定看的是左白右黑
    for (int x = right_limit; x > mid; --x)
    {
        // line[x-1] 白、line[x] 黑 → 从左往右是白→黑，即右边线
        if (line[x - 1] != 0 && line[x] == 0)
        {
            return x - 1;  // 记白点这一侧的 x
        }
    }
    return -1;  // 本行没找到右边
}

/*
 * ========== 模块：find_left_on_row ==========
 * 作用：在第 y 行左半边，从左往右找白道左外沿。
 * 一行示意：黑底 | 白道 | 黑底
 *                ^ 找这里（左黑右白）
 * 返回：左边线的 x；找不到返回 -1
 */
static int find_left_on_row(const std::uint8_t* binary, int width, int y)
{
    const std::uint8_t* line = binary + y * width;  // 第 y 行首地址
    const int mid = width / 2;                      // 只扫左半边
    const int left_limit = 8;                       // 躲开屏幕最左 8 像素边框

    // 从左往右扫，找黑→白交界
    for (int x = left_limit + 1; x < mid; ++x)
    {
        // line[x-1] 黑、line[x] 白 → 左边线
        if (line[x - 1] == 0 && line[x] != 0)
        {
            return x;  // 记白点这一侧的 x
        }
    }
    return -1;  // 本行没找到左边
}

/*
 * ========== 模块：find_track ==========
 * 作用：近处二值图滤波 → 逐行找左右边 → 算中线偏差 error_px。
 * 输入：
 *   gray     - 灰度图（简化版暂不用，以后对比度校验再用）
 *   binary   - 二值图，0 黑 1 白；本函数会先滤波改它
 *   width/height - 图像宽高，例如 160x120
 *   rows     - 输出：每行 left/right/center，没有边为 -1
 *   widths   - 学宽用（本版暂不用）
 *   roadside - 蓝色路面掩码（本版暂不用）
 * 输出：
 *   TrackResult.valid      - 这帧能不能用来转向
 *   TrackResult.error_px   - 中线相对图像中心的偏差，偏右为正
 *   TrackResult.valid_rows - 参与转向的有效中线行数
 */
TrackResult find_track(const std::uint8_t* gray, std::uint8_t* binary,
                       int width, int height, TrackRow* rows, TrackWidth* widths,
                       const std::uint8_t* roadside)
{
    (void)gray;      // 本版不用灰度，消掉未使用警告
    (void)widths;    // 学宽以后再写
    (void)roadside;  // 蓝底以后再写

    TrackResult result;  // 成员默认：0 / false / 0.0

    // 图太小，取邻居会越界
    if (width < 17 || height < 6)
    {
        return result;
    }

    // 清空上一帧残留的边线；等价 C：每行 left=right=center=-1
    std::fill_n(rows, height, TrackRow{});

    // 只处理偏下路面：120 行时 far_row=54（远处糊、易假边）
    const int far_row = height * 45 / 100;

    /*
     * ----- 八邻域滤波 -----
     * 看周围 8 格有多少白(=1)：
     *   >=5 → 置白；<=2 → 置黑；3~4 → 不动
     * y/x 各留 1 像素边，保证 i±1、i±width 不越界
     */
    for (int y = far_row - 1; y < height - 1; ++y)
    {
        for (int x = 1; x < width - 1; ++x)
        {
            const int i = y * width + x;  // 当前点一维下标

            // 上3 + 左右2 + 下3
            const int whites =
                binary[i - width - 1] + binary[i - width] + binary[i - width + 1] +
                binary[i - 1] + binary[i + 1] +
                binary[i + width - 1] + binary[i + width] + binary[i + width + 1];

            if (whites >= 5)
            {
                binary[i] = 1;  // 周围够白，当成白道
            }
            else if (whites <= 2)
            {
                binary[i] = 0;  // 周围太黑，清掉孤立白点
            }
        }
    }

    /*
     * ----- 逐行搜边 + 算中线误差 -----
     * 从近（画面下方）扫到 far_row；两边都有才算中线；
     * 转向统计只用更近的一段（约下 30% 高度）。
     */
    const int near_row = height - 2;  // 最底可用行（留 1 行边）
    int center_sum = 0;               // 近端中线 x 累加
    int valid_rows = 0;               // 近端有效行数

    for (int y = near_row; y >= far_row; --y)
    {
        const int left = find_left_on_row(binary, width, y);    // 左边 x
        const int right = find_right_on_row(binary, width, y);  // 右边 x

        rows[y].left = left;
        rows[y].right = right;

        // 缺边，或左右反了，本行作废
        if (left < 0 || right < 0 || left >= right)
        {
            continue;
        }

        const int center = (left + right) / 2;  // 本行中线
        rows[y].center = center;

        // 只拿近处行参与转向（120 行时约 y>=84）
        if (y >= height * 70 / 100)
        {
            center_sum += center;
            ++valid_rows;
        }
    }

    result.valid_rows = valid_rows;

    // 至少 8 行中线才信这帧
    if (valid_rows >= 8)
    {
        // 平均中线；图像中心约 (width-1)/2；偏右 → error_px 为正
        const float mean_center = static_cast<float>(center_sum) / valid_rows;
        result.error_px = mean_center - (width - 1) * 0.5f;
        result.valid = true;
    }

    return result;
}
