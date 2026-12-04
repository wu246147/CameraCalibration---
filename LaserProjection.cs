using HalconDotNet;

namespace MultiCameraCalibration
{
    /// <summary>
    /// 为点云验证和外参微调提供一致的亮线提取及平面求交。方法借用输入，不保存相机状态，
    /// 各调用方释放自身操作得到的 HALCON 对象和元组。
    /// </summary>
    internal static class LaserProjection
    {
        /// <summary>使用相同的 LinesGauss 模式获取亚像素亮线中心。</summary>
        /// <param name="image">借用已规范化为单通道字节灰度的 HALCON 图像。</param>
        /// <param name="sigma">有限正数，高斯尺度，单位为像素。</param>
        /// <param name="low">有限非负数，滞后连接的低响应阈值。</param>
        /// <param name="high">不小于低阈值的有限正数，滞后连接的高响应阈值。</param>
        /// <returns>亚像素亮线轮廓，由调用方释放。</returns>
        internal static HXLDCont DetectLines(HImage image, double sigma, double low, double high) =>
            image.LinesGauss(sigma, low, high, "light", "false", "none", "false");

        /// <summary>用固定内参把标定像素反投影到指定坐标系的 z=0 平面，保留米单位。</summary>
        /// <param name="intrinsics">借用 HALCON 内参元组，调用期间保持有效。</param>
        /// <param name="pose">平面到观察相机的 HALCON 位姿，平移为米。</param>
        /// <param name="rows">标定像素行坐标，包括已恢复的 ROI 偏移。</param>
        /// <param name="columns">与行等长的标定像素列坐标。</param>
        /// <param name="x">交点局部 X 坐标，单位为米，由调用方释放。</param>
        /// <param name="y">交点局部 Y 坐标，单位为米，由调用方释放。</param>
        internal static void IntersectPlane(HTuple intrinsics, HTuple pose, HTuple rows, HTuple columns,
            out HTuple x, out HTuple y) =>
            HOperatorSet.ImagePointsToWorldPlane(intrinsics, pose, rows, columns, "m", out x, out y);
    }
}
