using System;
using System.IO;
using System.Linq;
using System.Runtime.InteropServices;
using System.Windows;
using System.Windows.Media;
using System.Windows.Media.Imaging;
using System.Windows.Media.Media3D;
using CalibrationVerification;
using HalconDotNet;

namespace MultiCameraCalibration.LaserRefinement
{
    /// <summary>
    /// 一路圆点板图或激光图的预览快照。灰度位图和检测叠加均经过冻结，可在后台生成并交给 UI。
    /// 快照不持有相机帧、HALCON 句柄或坐标转换状态，检测失败时仍可显示原图。
    /// </summary>
    internal sealed class RefinementFramePreview
    {
        /// <summary>未叠加的灰度图。图像无法读取时为空。</summary>
        public BitmapSource Preview { get; }

        /// <summary>与原始帧坐标对齐的圆点十字或激光中心线，检测失败时为空。</summary>
        public Geometry Overlay { get; }

        /// <summary>与激光图同坐标的有效板区轮廓。圆点未定位时为空。</summary>
        public Geometry BoardRegion { get; private set; }

        /// <summary>圆点板的独立观测，临时供同机激光预览使用。只在线程发布预览前赋值。</summary>
        internal RefinementBoard BoardObservation { get; private set; }

        /// <summary>图像检测的摘要或失败原因，供所选相机的预览显示。</summary>
        public string Detail { get; }

        /// <summary>保存已经冻结的预览和叠加对象，确保换页和后台任务之间不共享图像句柄。</summary>
        /// <param name="preview">冻结的字节灰度图，可为空。</param>
        /// <param name="overlay">冻结的像素叠加层，可为空。</param>
        /// <param name="detail">适用于该帧的中文检测摘要或错误。</param>
        private RefinementFramePreview(BitmapSource preview, Geometry overlay, string detail)
        {
            Preview = preview;
            Overlay = overlay;
            Detail = detail;
        }

        /// <summary>用当前微调的板检测算法定位圆点，以 ROI 原始像素坐标绘制十字标记。</summary>
        /// <param name="source">已完成采集的原始 HALCON 图像，借用至预览生成结束。</param>
        /// <param name="camera">与该帧对应的固定内参和取像窗口，调用期间保持有效。</param>
        /// <param name="descriptor">用户选择的板描述路径。缺失时返回仅含原图的预览。</param>
        /// <param name="window">历史摆位中记录的取像窗口和翻转。实时预览留空，沿用当前连接核对的窗口。</param>
        /// <returns>冻结快照，其中检测失败原因独立于采集和保存。</returns>
        internal static RefinementFramePreview Board(HImage source, VerificationCamera camera, string descriptor,
            (string Serial, int Width, int Height, int X, int Y, bool FlipX, bool FlipY)? window = null)
        {
            RefinementBoard board = null;
            RefinementFramePreview preview = Create(source, image =>
            {
                if (!File.Exists(descriptor))
                    return (null, "请选择圆点板描述文件以显示圆点检测。");
                image.GetImageSize(out int width, out int height);
                int expectedWidth = window?.Width ?? camera.FrameWidth, expectedHeight = window?.Height ?? camera.FrameHeight;
                if (width != expectedWidth || height != expectedHeight)
                    return (null, $"图像尺寸 {width}×{height}，当前取像窗口为 {expectedWidth}×{expectedHeight}。");

                int offsetX = window?.X ?? camera.Roi?.OffsetX ?? 0;
                int offsetY = window?.Y ?? camera.Roi?.OffsetY ?? 0;
                board = RefinementObservations.FindBoard(image, descriptor, camera, offsetX, offsetY);
                double radius = Math.Max(4, width / 210.0);
                var overlay = new StreamGeometry();
                using (StreamGeometryContext drawing = overlay.Open())
                {
                    for (int i = 0; i < board.Rows.Length; i++)
                    {
                        // 检测返回标定方向的完整像素。预览仍是 ROI 图，因此减去实际起点。
                        double x = board.Columns[i] - offsetX, y = board.Rows[i] - offsetY;
                        drawing.BeginFigure(new Point(x - radius, y), false, false);
                        drawing.LineTo(new Point(x + radius, y), true, false);
                        drawing.BeginFigure(new Point(x, y - radius), false, false);
                        drawing.LineTo(new Point(x, y + radius), true, false);
                    }
                }
                overlay.Freeze();
                return (overlay, $"检测到 {board.Rows.Length} 个圆点。");
            }, window?.FlipX ?? false, window?.FlipY ?? false);
            preview.BoardObservation = board;
            return preview;
        }

        /// <summary>绘制当前 LinesGauss 提取的激光中心线。圆点已定位时叠加拟合所用板区并报告各阶段点数。</summary>
        /// <param name="source">原始单通道或 RGB 图像，由采集方持有。</param>
        /// <param name="camera">该路的固定内参与光平面，调用期间不得释放。</param>
        /// <param name="frame">历史摆位记录的窗口与方向，用于把局部像素还原至完整标定坐标。</param>
        /// <param name="board">同机同摆位的圆点观测。为空时只显示全图检测结果。</param>
        /// <param name="whiteRegion">描述文件记录的白区。为空或与圆点分布不符时使用圆点凸包。</param>
        /// <param name="settings">高斯尺度、双阈值和最少线段点数。参数无效时传空并只显示原图。</param>
        /// <returns>冻结的灰度、亮线及板区几何快照。板区无法计算时保留已检测的亮线。</returns>
        internal static RefinementFramePreview Laser(HImage source, VerificationCamera camera,
            (string Serial, int Width, int Height, int X, int Y, bool FlipX, bool FlipY) frame,
            RefinementBoard board, Point[] whiteRegion, (double Sigma, double Low, double High, int Minimum)? settings)
        {
            Geometry outline = null;
            RefinementFramePreview preview = Create(source, image =>
            {
                if (!settings.HasValue)
                    return (null, "激光检测参数有误，请检查尺度、阈值和最少点数。");

                var parameters = settings.Value;
                var overlay = new StreamGeometry();
                int detected = 0, retained = 0;
                using (HXLDCont lines = LaserProjection.DetectLines(image, parameters.Sigma, parameters.Low, parameters.High))
                {
                    using (StreamGeometryContext drawing = overlay.Open())
                    {
                        int count = lines.CountObj();
                        for (int i = 1; i <= count; i++)
                        {
                            using (HXLDCont line = lines.SelectObj(i))
                            {
                                line.GetContourXld(out HTuple rows, out HTuple columns);
                                using (rows)
                                using (columns)
                                {
                                    detected += rows.Length;
                                    if (rows.Length < parameters.Minimum)
                                        continue;
                                    double[] r = rows.DArr, c = columns.DArr;
                                    drawing.BeginFigure(new Point(c[0], r[0]), false, false);
                                    for (int j = 1; j < r.Length; j++)
                                        drawing.LineTo(new Point(c[j], r[j]), true, false);
                                    retained += rows.Length;
                                }
                            }
                        }
                    }
                    overlay.Freeze();
                    string summary = $"全图 {detected} 点，长度筛选后 {retained} 点。";
                    if (board == null)
                        return (overlay, summary + "圆点未定位，无法筛选板区。");

                    try
                    {
                        Point[] region = RefinementObservations.SelectBoardRegion(board, whiteRegion);
                        outline = ProjectBoardRegion(board, region, camera, frame.X, frame.Y);
                        RefinementLaser laser = RefinementObservations.ReadLaser(lines, camera, frame.X, frame.Y, board, region, parameters.Minimum);
                        return (overlay, laser.Summary + "黄框为有效板区。");
                    }
                    catch (Exception error) when (error is HalconException || error is InvalidOperationException)
                    {
                        return (overlay, summary + $"板区检查失败。{error.Message}");
                    }
                }
            }, frame.FlipX, frame.FlipY);
            preview.BoardRegion = outline;
            return preview;
        }

        /// <summary>将实际筛选用的板区投影到激光图。沿各边均匀取样，使显示轮廓随镜头畸变弯曲。</summary>
        /// <param name="board">同一路相机的独立板位姿。</param>
        /// <param name="region">板坐标内以米为单位的多边形顶点。</param>
        /// <param name="camera">使用该像素方向和分辨率的固定内参。</param>
        /// <param name="offsetX">图像窗口起始列，单位为标定像素。</param>
        /// <param name="offsetY">图像窗口起始行，单位为标定像素。</param>
        /// <returns>与灰度预览使用相同局部像素的冻结板区轮廓。</returns>
        /// <exception cref="InvalidOperationException">所选板区投影到相机背面。</exception>
        private static Geometry ProjectBoardRegion(RefinementBoard board, Point[] region, VerificationCamera camera, int offsetX, int offsetY)
        {
            const int samplesPerSide = 12;
            Point3D[] points = region.SelectMany((first, index) =>
                Enumerable.Range(0, samplesPerSide).Select(step =>
                {
                    Point p = first + (region[(index + 1) % region.Length] - first) * (step / (double)samplesPerSide);
                    return board.ToCamera.Transform(new Point3D(p.X, p.Y, 0));
                })).ToArray();
            if (points.Any(p => !(p.Z > 0)))
                throw new InvalidOperationException("板区投影到了相机背面。");
            using (var xs = new HTuple(points.Select(p => p.X).ToArray()))
            using (var ys = new HTuple(points.Select(p => p.Y).ToArray()))
            using (var zs = new HTuple(points.Select(p => p.Z).ToArray()))
            {
                HOperatorSet.Project3dPoint(xs, ys, zs, camera.Intrinsics, out HTuple rows, out HTuple columns);
                using (rows)
                using (columns)
                {
                    double[] r = rows.DArr, c = columns.DArr;
                    var outline = new StreamGeometry();
                    using (StreamGeometryContext drawing = outline.Open())
                    {
                        drawing.BeginFigure(new Point(c[0] - offsetX, r[0] - offsetY), false, true);
                        for (int i = 1; i < r.Length; i++)
                            drawing.LineTo(new Point(c[i] - offsetX, r[i] - offsetY), true, false);
                    }
                    outline.Freeze();
                    return outline;
                }
            }
        }

        /// <summary>复制安全的托管位图，并在同一灰度帧上执行可选检测，保留预览与检测各自的错误原因。</summary>
        /// <param name="source">借用至本次同步处理结束的源图像。</param>
        /// <param name="detect">同步生成冻结叠加和说明的回调，只在灰度副本有效时调用。</param>
        /// <param name="flipX">将图像列轴转至标定方向时为真。</param>
        /// <param name="flipY">将图像行轴转至标定方向时为真。</param>
        /// <returns>不依赖任何相机帧缓冲的预览快照。</returns>
        private static RefinementFramePreview Create(HImage source, Func<HImage, (Geometry Overlay, string Detail)> detect,
            bool flipX, bool flipY)
        {
            BitmapSource preview = null;
            try
            {
                using (HImage frame = RefinementObservations.PrepareFrame(source, flipX, flipY))
                {
                    IntPtr address = frame.GetImagePointer1(out string type, out int width, out int height);
                    if (type != "byte")
                        throw new InvalidOperationException($"灰度预览图格式为 {type}。");
                    var pixels = new byte[checked(width * height)];
                    Marshal.Copy(address, pixels, 0, pixels.Length);
                    GC.KeepAlive(frame);
                    preview = BitmapSource.Create(width, height, 96, 96, PixelFormats.Gray8, null, pixels, width);
                    preview.Freeze();
                    var detected = detect(frame);
                    return new RefinementFramePreview(preview, detected.Overlay, detected.Detail);
                }
            }
            catch (Exception error) when (error is HalconException || error is InvalidOperationException || error is ArgumentException)
            {
                string stage = preview == null ? "无法显示图像" : "检测未通过";
                return new RefinementFramePreview(preview, null, $"{stage}。{error.Message}");
            }
        }
    }
}
