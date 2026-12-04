using System;
using System.Collections.Generic;
using System.IO;
using System.Runtime.InteropServices;
using System.Threading.Tasks;
using System.Windows;
using System.Windows.Media;
using System.Windows.Media.Imaging;
using System.Windows.Media.Media3D;
using HalconDotNet;

namespace CalibrationVerification
{
    /// <summary>
    /// 保存单路图像的验证结果。灰度图、图像坐标中的亚像素轮廓和参考相机坐标中的点云均已冻结，
    /// 可从计算线程交给 WPF 界面显示。点云单位为毫米，未检测到有效激光时集合为空。
    /// </summary>
    internal sealed class LaserResult
    {
        /// <summary>用于预览的灰度图，与取像窗口使用相同的像素尺寸。</summary>
        internal readonly BitmapSource Preview;

        /// <summary>相对于预览左上角的二维激光中心线，坐标单位为像素。</summary>
        internal readonly Geometry Contours;

        /// <summary>已统一到参考相机坐标系的点，单位为毫米。</summary>
        internal readonly Point3DCollection Points;

        /// <summary>
        /// 组合已冻结的预览、轮廓和点云，以便验证窗口按相机索引显示。
        /// </summary>
        /// <param name="preview">已冻结的灰度预览图。</param>
        /// <param name="contours">已冻结的二维轮廓，允许为空几何对象。</param>
        /// <param name="points">已冻结的点云集合，允许零个点。</param>
        internal LaserResult(BitmapSource preview, Geometry contours, Point3DCollection points)
        {
            Preview = preview;
            Contours = contours;
            Points = points;
        }
    }

    /// <summary>
    /// 提取各相机的激光中心线，并将有效交点统一到参考相机坐标系。
    /// 处理期间借用标定参数和源图像，工作线程只处理各自的相机与结果。
    /// </summary>
    internal static class LaserReconstruction
    {
        /// <summary>
        /// 按同一文件名读取一轮离线图像。路径由首台相机的文件推导，逐台检查文件是否可读。
        /// 失败时释放本轮已读图像。
        /// </summary>
        /// <param name="firstFile">首台相机目录内的图像完整路径。</param>
        /// <param name="cameras">按相机 ID 升序排列的当前配置。</param>
        /// <returns>与配置顺序一致的图像数组，由调用方负责释放元素。</returns>
        /// <exception cref="IOException">目录名、配对文件或图像内容无效。</exception>
        internal static HImage[] ReadImages(string firstFile, IReadOnlyList<VerificationCamera> cameras)
        {
            var firstDirectory = new DirectoryInfo(Path.GetDirectoryName(firstFile));
            if (!firstDirectory.Name.Equals(cameras[0].Name, StringComparison.OrdinalIgnoreCase) || firstDirectory.Parent == null)
                throw new IOException($"请从离线图像组的 {cameras[0].Name} 子目录选择图像。");

            string fileName = Path.GetFileName(firstFile);
            var images = new HImage[cameras.Count];
            try
            {
                for (int i = 0; i < images.Length; i++)
                {
                    string path = Path.Combine(firstDirectory.Parent.FullName, cameras[i].Name, fileName);
                    if (!File.Exists(path))
                        throw new FileNotFoundException($"{cameras[i].Name} 缺少同组图像 {fileName}。", path);
                    try
                    {
                        images[i] = new HImage(path);
                    }
                    catch (HalconException ex)
                    {
                        throw new IOException($"{cameras[i].Name} 无法读取图像 {path}。{ex.Message}", ex);
                    }
                }
                return images;
            }
            catch
            {
                foreach (HImage image in images)
                    image?.Dispose();
                throw;
            }
        }

        /// <summary>
        /// 并行处理一轮图像，在每路结果中保留相机身份对应的索引。所有返回点已处于同一坐标系，
        /// 界面可直接叠加显示，保留各路重复观测供检查标定误差。
        /// </summary>
        /// <param name="cameras">按相机 ID 排序的配置，处理期间保持有效且不可修改。</param>
        /// <param name="images">与配置等长且逐项对应的非空 HALCON 图像，调用方负责释放。</param>
        /// <param name="sigma">激光线检测的高斯尺度，单位为像素，须为有限正数。</param>
        /// <param name="low">滞后连接的低响应阈值，须为有限非负数且不大于高阈值。</param>
        /// <param name="high">用于确认中心线起点的高响应阈值，须为有限正数。</param>
        /// <param name="minPoints">每段中心线保留所需的最少采样点数，须大于等于 2。</param>
        /// <returns>按配置顺序排列的冻结结果，允许个别相机或整组找不到激光。</returns>
        /// <exception cref="AggregateException">处理失败，内含相机名及图像或算法错误。</exception>
        internal static LaserResult[] Run(IReadOnlyList<VerificationCamera> cameras, HImage[] images,
            double sigma, double low, double high, int minPoints)
        {
            var results = new LaserResult[cameras.Count];
            Parallel.For(0, cameras.Count, i =>
            {
                try
                {
                    results[i] = Reconstruct(cameras[i], images[i], sigma, low, high, minPoints);
                }
                catch (Exception ex)
                {
                    throw new InvalidOperationException($"{cameras[i].Name} 激光重建失败。{ex.Message}", ex);
                }
            });
            return results;
        }

        /// <summary>
        /// 校验图像尺寸后提取亮线中心。预览使用图像内坐标，启用 ROI 时先补回标定像素偏移再与光平面求交，
        /// 再按预先复合的矩阵变换到参考相机。
        /// </summary>
        /// <param name="camera">当前相机的内参、光平面、外参和成像配置。</param>
        /// <param name="image">当前相机的图像。借用图像，临时灰度图由本方法释放。</param>
        /// <param name="sigma">用于亮线提取的高斯尺度，单位为像素，须为有限正数。</param>
        /// <param name="low">滞后连接的低响应阈值，须为有限非负数且不大于高阈值。</param>
        /// <param name="high">滞后连接的高响应阈值，须为有限正数。</param>
        /// <param name="minPoints">保留单段中心线所需的最少采样点数，须大于等于 2。</param>
        /// <returns>同一相机的冻结灰度预览、轮廓叠加层和毫米点云。</returns>
        /// <exception cref="InvalidOperationException">尺寸与当前 ROI 或标定图像不匹配，或通道数不支持。</exception>
        private static LaserResult Reconstruct(VerificationCamera camera, HImage image,
            double sigma, double low, double high, int minPoints)
        {
            image.GetImageSize(out int width, out int height);
            if (width != camera.FrameWidth || height != camera.FrameHeight)
                throw new InvalidOperationException($"图像尺寸为 {width}×{height}，当前配置要求 {camera.ImageSize}（{(camera.Roi == null ? "标定图像" : "Param.xml ROI")}）。");

            int offsetX = camera.Roi?.OffsetX ?? 0;
            int offsetY = camera.Roi?.OffsetY ?? 0;

            int channels = image.CountChannels();
            if (channels != 1 && channels != 3)
                throw new InvalidOperationException($"图像为 {channels} 通道，仅支持单通道或 RGB 图像。");

            using (HImage gray = channels == 3 ? image.Rgb1ToGray() : null)
            using (HImage scaled = (gray ?? image).GetImageType() == "byte" ? null : (gray ?? image).ScaleImageMax())
            {
                HImage input = scaled ?? gray ?? image;
                var contours = new StreamGeometry();
                var points = new Point3DCollection();
                using (HXLDCont lines = DetectLines(input, sigma, low, high))
                using (StreamGeometryContext drawing = contours.Open())
                {
                    int count = lines.CountObj();
                    double[] lightToCamera = camera.LightToCamera.DArr;
                    for (int index = 1; index <= count; index++)
                    {
                        using (HXLDCont line = lines.SelectObj(index))
                        {
                            line.GetContourXld(out HTuple rows, out HTuple columns);
                            using (rows)
                            using (columns)
                            {
                                if (rows.Length < minPoints)
                                    continue;

                                double[] pixelRows = rows.DArr;
                                double[] pixelColumns = columns.DArr;
                                drawing.BeginFigure(new Point(pixelColumns[0], pixelRows[0]), false, false);
                                for (int j = 1; j < pixelRows.Length; j++)
                                    drawing.LineTo(new Point(pixelColumns[j], pixelRows[j]), true, false);

                                // 偏移属于标定像素坐标。先恢复原始射线，再用现有光平面求交，长度保持为米。
                                using (HTuple calibrationRows = offsetY == 0 ? null : rows + offsetY)
                                using (HTuple calibrationColumns = offsetX == 0 ? null : columns + offsetX)
                                {
                                    IntersectPlane(camera.Intrinsics, camera.LightPose,
                                        calibrationRows ?? rows, calibrationColumns ?? columns, out HTuple x, out HTuple y);
                                    using (x)
                                    using (y)
                                        AppendPoints(x, y, lightToCamera, camera.LightToReference, points);
                                }
                            }
                        }
                    }
                }
                contours.Freeze();
                points.Freeze();
                IntPtr address = input.GetImagePointer1(out string type, out _, out _);
                if (type != "byte")
                    throw new InvalidOperationException($"灰度图转换后仍为 {type} 类型。");
                var pixels = new byte[checked(width * height)];
                Marshal.Copy(address, pixels, 0, pixels.Length);
                GC.KeepAlive(input);
                BitmapSource preview = BitmapSource.Create(width, height, 96, 96, PixelFormats.Gray8, null, pixels, width);
                preview.Freeze();
                return new LaserResult(preview, contours, points);
            }
        }

        /// <summary>使用验证界面的亮线提取方式获取亚像素中心线，供融合预览和外参微调共用。</summary>
        /// <param name="image">借用已规范化为单通道字节灰度的 HALCON 图像。</param>
        /// <param name="sigma">有限正数，高斯尺度，单位为像素。</param>
        /// <param name="low">有限非负数，滞后连接的低响应阈值。</param>
        /// <param name="high">不小于低阈值的有限正数，滞后连接的高响应阈值。</param>
        /// <returns>亚像素亮线轮廓，由调用方释放。</returns>
        internal static HXLDCont DetectLines(HImage image, double sigma, double low, double high) =>
            image.LinesGauss(sigma, low, high, "light", "false", "none", "false");

        /// <summary>用固定内参把标定像素反投影到指定局部坐标系的 z=0 平面，保留米单位。</summary>
        /// <param name="intrinsics">借用 HALCON 内参元组，调用期间保持有效。</param>
        /// <param name="pose">平面到观察相机的 HALCON 位姿，平移为米。</param>
        /// <param name="rows">标定像素行坐标，包括已恢复的 ROI 偏移。</param>
        /// <param name="columns">与行等长的标定像素列坐标。</param>
        /// <param name="x">交点局部 X 坐标，单位为米，由调用方释放。</param>
        /// <param name="y">交点局部 Y 坐标，单位为米，由调用方释放。</param>
        internal static void IntersectPlane(HTuple intrinsics, HTuple pose, HTuple rows, HTuple columns,
            out HTuple x, out HTuple y) =>
            HOperatorSet.ImagePointsToWorldPlane(intrinsics, pose, rows, columns, "m", out x, out y);

        /// <summary>
        /// 将光平面 z=0 上的交点变换到参考相机，并丢弃非有限坐标和位于本机相机背面的交点。
        /// 只有加入显示集合时才从米换算到毫米。
        /// </summary>
        /// <param name="x">激光平面坐标的 X 元组，单位为米，保持有效至调用结束。</param>
        /// <param name="y">激光平面坐标的 Y 元组，单位为米，长度与 X 一致。</param>
        /// <param name="lightToCamera">光平面到本机的 3×4 行主序矩阵，第三行用于判定相机深度。</param>
        /// <param name="lightToReference">光平面到参考相机的 3×4 HALCON 矩阵，平移单位为米。</param>
        /// <param name="points">当前线程持有的未冻结集合。追加有效点，保留先前结果。</param>
        private static void AppendPoints(HTuple x, HTuple y, double[] lightToCamera,
            HTuple lightToReference, Point3DCollection points)
        {
            // HALCON 要求三轴元组等长，光平面的所有点使用同样的零高度。
            using (var zero = new HTuple(new double[x.Length]))
            {
                HOperatorSet.AffineTransPoint3d(lightToReference, x, y, zero, out HTuple qx, out HTuple qy, out HTuple qz);
                using (qx)
                using (qy)
                using (qz)
                {
                    double[] planeX = x.DArr, planeY = y.DArr;
                    double[] px = qx.DArr, py = qy.DArr, pz = qz.DArr;
                    for (int i = 0; i < px.Length; i++)
                    {
                        double depth = lightToCamera[8] * planeX[i] + lightToCamera[9] * planeY[i] + lightToCamera[11];
                        double xMm = px[i] * 1000, yMm = py[i] * 1000, zMm = pz[i] * 1000;
                        if (depth > 0 && !double.IsInfinity(depth) &&
                            !double.IsNaN(xMm) && !double.IsNaN(yMm) && !double.IsNaN(zMm) &&
                            !double.IsInfinity(xMm) && !double.IsInfinity(yMm) && !double.IsInfinity(zMm))
                            points.Add(new Point3D(xMm, yMm, zMm));
                    }
                }
            }
        }
    }
}
