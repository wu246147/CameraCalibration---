using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using System.Windows;
using System.Windows.Media.Media3D;
using HalconDotNet;

namespace CalibrationVerification
{
    /// <summary>
    /// 一路圆点板观测的托管快照。位姿由本机固定内参独立定位，三维圆点使用描述文件中的板坐标，
    /// 二维观测存为恢复 ROI 偏移后的像素。数组在快照构造后保持不变。
    /// </summary>
    internal sealed class RefinementBoard
    {
        /// <summary>板坐标到本机相机坐标，平移为米。</summary>
        internal readonly Matrix3D ToCamera;

        /// <summary>三维板坐标（米）与标定像素行列，三个数组逐项对应。</summary>
        internal readonly Point3D[] Marks;
        internal readonly double[] Rows, Columns;

        /// <summary>建立一份对应关系完整的圆点板观测，供独立投影和板内筛选使用。</summary>
        /// <param name="toCamera">圆点板到观察相机的刚体矩阵，平移为米。</param>
        /// <param name="marks">已识别圆点的板坐标，单位为米，至少包含六点。</param>
        /// <param name="rows">与圆点逐项对应的图像行，单位为标定像素。</param>
        /// <param name="columns">与圆点逐项对应的图像列，单位为标定像素。</param>
        internal RefinementBoard(Matrix3D toCamera, Point3D[] marks, double[] rows, double[] columns)
        {
            ToCamera = toCamera;
            Marks = marks;
            Rows = rows;
            Columns = columns;
        }
    }

    /// <summary>
    /// 使用验证项目现有 HALCON 激光算子和当前固定内参，从一组实际图像建立拟合观测。
    /// 中间 HALCON 图像、模型和元组只在处理调用期间使用，传给优化器的数据均为托管值。
    /// </summary>
    internal static class RefinementObservations
    {
        /// <summary>每组每路保留的点数上限。按轮廓顺序均匀抽样，原外参与候选共享所保留的点。</summary>
        internal const int MaximumPoints = 1200;

        /// <summary>圆点板独立位姿需要通过的重投影 RMS 上限，单位为像素。</summary>
        internal const double MaximumBoardRms = 1;

        /// <summary>把 HALCON 行主序 3×4（列向量）刚体矩阵转成 WPF 的行向量表示。</summary>
        /// <param name="matrix">借用 HALCON 12 项矩阵，平移为米。</param>
        /// <returns>同方向同单位的 WPF 齐次矩阵。</returns>
        internal static Matrix3D FromHalcon(HTuple matrix)
        {
            double[] m = matrix.DArr;
            return new Matrix3D(m[0], m[4], m[8], 0, m[1], m[5], m[9], 0,
                m[2], m[6], m[10], 0, m[3], m[7], m[11], 1);
        }

        /// <summary>将 WPF 刚体变换按 HALCON 的 3×4 矩阵顺序转回位姿，保留 HALCON 的位姿类型。</summary>
        /// <param name="matrix">由调用方持有的刚体矩阵，平移为米。</param>
        /// <returns>由调用方释放的 HALCON 位姿元组，可交给 WritePose 或反投影算子。</returns>
        internal static HTuple ToPose(Matrix3D matrix)
        {
            using (var m = new HTuple(new[] { matrix.M11, matrix.M21, matrix.M31, matrix.OffsetX,
                matrix.M12, matrix.M22, matrix.M32, matrix.OffsetY,
                matrix.M13, matrix.M23, matrix.M33, matrix.OffsetZ }))
            {
                HOperatorSet.HomMat3dToPose(m, out HTuple pose);
                return pose;
            }
        }

        /// <summary>
        /// 在规范化方向的 ROI 图上寻找已知圆点板，以局部主点检测后，使用完整标定像素及固定内参重新估计板位姿。
        /// 各相机各自估计位姿，微调约束中的板面仅采用参考相机观测。
        /// </summary>
        /// <param name="path">对应相机的纯圆点图路径。</param>
        /// <param name="descriptor">当前批次共用的 HALCON 平面圆点板描述路径。</param>
        /// <param name="camera">借用本机内参配置，操作期间保持有效。</param>
        /// <param name="frame">图像尺寸、实际标定像素的 ROI 起点及相对标定轴翻转。</param>
        /// <returns>本机板位姿和匹配的圆点对应关系。</returns>
        /// <exception cref="InvalidOperationException">物方远心模型无法独立定位板深、图像异常、圆点不足或板位姿不满足质量要求。</exception>
        /// <exception cref="HalconException">图像、描述文件或固定内参不足以完成板检测或位姿估计。</exception>
        internal static RefinementBoard FindBoard(string path, string descriptor, VerificationCamera camera,
            (string Serial, int Width, int Height, int X, int Y, bool FlipX, bool FlipY) frame)
        {
            string modelName = camera.Intrinsics[0].S;
            // 物方远心投影无法由单张平面照片恢复光轴方向平移，仅像方远心的模型仍属物方透视。
            if (modelName.Contains("telecentric") && !modelName.Contains("_image_side_telecentric_"))
                throw new InvalidOperationException("物方远心相机无法由单张圆点图独立确定板面深度，当前微调流程需要物方透视相机。");
            int length = camera.Intrinsics.Length;
            using (HImage image = OpenFrame(path, frame))
            using (var fields = new HTuple(new[] { length - 4, length - 3 }))
            using (var values = new HTuple(new[] { camera.Intrinsics[length - 4].D - frame.X, camera.Intrinsics[length - 3].D - frame.Y }))
            using (HTuple centered = camera.Intrinsics.TupleReplace(fields, values))
            using (var sizeFields = new HTuple(new[] { length - 2, length - 1 }))
            using (var size = new HTuple(new[] { frame.Width, frame.Height }))
            using (HTuple local = centered.TupleReplace(sizeFields, size))
            using (var empty = new HTuple())
            {
                HOperatorSet.CreateCalibData("calibration_object", 1, 1, out HTuple model);
                using (model)
                {
                    try
                    {
                        HOperatorSet.SetCalibDataCamParam(model, 0, empty, local);
                        HOperatorSet.SetCalibDataCalibObject(model, 0, descriptor);
                        HOperatorSet.FindCalibObject(image, model, 0, 0, 0, empty, empty);
                        HOperatorSet.GetCalibDataObservPoints(model, 0, 0, 0, out HTuple rows, out HTuple columns,
                            out HTuple indices, out HTuple roughPose);
                        using (rows)
                        using (columns)
                        using (indices)
                        using (roughPose)
                        using (HTuple fullRows = rows + frame.Y)
                        using (HTuple fullColumns = columns + frame.X)
                        {
                            if (indices.Length < 6)
                                throw new InvalidOperationException("有效的圆点不足六个。");
                            double[] boardX = ReadMarks(model, "x"), boardY = ReadMarks(model, "y"), boardZ = ReadMarks(model, "z");
                            if (boardZ.Any(z => Math.Abs(z) > 1e-9))
                                throw new InvalidOperationException("标定板描述必须使用板面 z=0 的平面坐标。");
                            Point3D[] marks = indices.LArr.Select(i => new Point3D(boardX[i], boardY[i], boardZ[i])).ToArray();
                            using (var x = new HTuple(marks.Select(point => point.X).ToArray()))
                            using (var y = new HTuple(marks.Select(point => point.Y).ToArray()))
                            using (var z = new HTuple(marks.Select(point => point.Z).ToArray()))
                            {
                                HOperatorSet.VectorToPose(x, y, z, fullRows, fullColumns, camera.Intrinsics,
                                    "iterative", "error", out HTuple pose, out HTuple quality);
                                using (pose)
                                using (quality)
                                {
                                    HOperatorSet.PoseToHomMat3d(pose, out HTuple matrix);
                                    using (matrix)
                                    {
                                        var result = new RefinementBoard(FromHalcon(matrix), marks, fullRows.DArr, fullColumns.DArr);
                                        double rms = Rms(Reprojection(result, result.ToCamera, camera.Intrinsics));
                                        if (!(rms <= MaximumBoardRms))
                                            throw new InvalidOperationException($"圆点板独立定位重投影 RMS 为 {rms:F3} 像素，超过 {MaximumBoardRms} 像素。");
                                        return result;
                                    }
                                }
                            }
                        }
                    }
                    finally
                    {
                        HOperatorSet.ClearCalibData(model);
                    }
                }
            }
        }

        /// <summary>读取 HALCON 标定模型中描述文件给出的单轴圆点坐标。</summary>
        /// <param name="model">借用已载入板描述的单相机 HALCON 标定模型。</param>
        /// <param name="axis">模型的 x、y 或 z 数据项名称。</param>
        /// <returns>按 HALCON 圆点索引排序的板坐标，单位为米。</returns>
        private static double[] ReadMarks(HTuple model, string axis)
        {
            HOperatorSet.GetCalibData(model, "calib_obj", 0, axis, out HTuple values);
            using (values)
                return values.DArr;
        }

        /// <summary>
        /// 提取亚像素亮线，以本机圆点板观测的凸包为有效板区。先用同一批像素在板面求交筛选，
        /// 再在已验收光平面求交并转到本机相机坐标。筛选与待估外参无关，留出评价复用同一点集。
        /// </summary>
        /// <param name="path">对应相机的逐台曝光激光图路径。</param>
        /// <param name="camera">提供固定内参及光平面，处理期间不得释放。</param>
        /// <param name="frame">和同组圆点图共用的标定像素窗口及相对方向。</param>
        /// <param name="board">同机同摆位的圆点板观测，用于排除板外反光。</param>
        /// <param name="settings">验证窗口的高斯尺度、响应阈值和最短线段点数。</param>
        /// <returns>板内样本点，本机相机坐标，单位为米。</returns>
        /// <exception cref="InvalidOperationException">圆点分布不能形成有效板区，或板内有效激光点不足二十个。</exception>
        internal static Point3D[] ReadLaser(string path, VerificationCamera camera,
            (string Serial, int Width, int Height, int X, int Y, bool FlipX, bool FlipY) frame,
            RefinementBoard board, (double Sigma, double Low, double High, int Minimum) settings)
        {
            Point[] hull = Hull(board.Marks);
            Matrix3D lightToLocal = FromHalcon(camera.LightToCamera);
            var points = new List<Point3D>();
            using (HImage image = OpenFrame(path, frame))
            using (HTuple boardPose = ToPose(board.ToCamera))
            using (HXLDCont lines = LaserReconstruction.DetectLines(image, settings.Sigma, settings.Low, settings.High))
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
                            if (rows.Length < settings.Minimum)
                                continue;
                            using (HTuple fullRows = rows + frame.Y)
                            using (HTuple fullColumns = columns + frame.X)
                            {
                                LaserReconstruction.IntersectPlane(camera.Intrinsics, boardPose, fullRows, fullColumns,
                                    out HTuple boardX, out HTuple boardY);
                                using (boardX)
                                using (boardY)
                                {
                                    double[] bx = boardX.DArr, by = boardY.DArr, r = fullRows.DArr, c = fullColumns.DArr;
                                    var chosenRows = new List<double>();
                                    var chosenColumns = new List<double>();
                                    for (int j = 0; j < bx.Length; j++)
                                    {
                                        var point = new Point(bx[j], by[j]);
                                        if (board.ToCamera.Transform(new Point3D(point.X, point.Y, 0)).Z > 0 &&
                                            Enumerable.Range(0, hull.Length).All(k =>
                                                Vector.CrossProduct(hull[(k + 1) % hull.Length] - hull[k], point - hull[k]) >= 0))
                                        {
                                            chosenRows.Add(r[j]);
                                            chosenColumns.Add(c[j]);
                                        }
                                    }
                                    if (chosenRows.Count == 0)
                                        continue;
                                    using (var rp = new HTuple(chosenRows.ToArray()))
                                    using (var cp = new HTuple(chosenColumns.ToArray()))
                                    {
                                        LaserReconstruction.IntersectPlane(camera.Intrinsics, camera.LightPose, rp, cp,
                                            out HTuple lightX, out HTuple lightY);
                                        using (lightX)
                                        using (lightY)
                                        {
                                            double[] lx = lightX.DArr, ly = lightY.DArr;
                                            for (int j = 0; j < lx.Length; j++)
                                            {
                                                Point3D p = lightToLocal.Transform(new Point3D(lx[j], ly[j], 0));
                                                if (p.Z > 0 && (p - new Point3D()).LengthSquared < double.PositiveInfinity)
                                                    points.Add(p);
                                            }
                                        }
                                    }
                                }
                            }
                        }
                    }
                }
            }
            if (points.Count < 20)
                throw new InvalidOperationException($"板内只有 {points.Count} 个有效激光点，至少需要 20 个。");
            return points.Count <= MaximumPoints ? points.ToArray() : Enumerable.Range(0, MaximumPoints)
                .Select(i => points[(int)((long)i * (points.Count - 1) / (MaximumPoints - 1))]).ToArray();
        }

        /// <summary>构建检出的圆点中心凸包，作为保守板内区域，排除边框及未被观察覆盖的边缘。</summary>
        /// <param name="marks">描述文件中已检出圆点的板坐标，单位为米。</param>
        /// <returns>逆时针排列的凸包顶点，不重复首尾点。</returns>
        /// <exception cref="InvalidOperationException">圆点共线或有效顶点不足三个。</exception>
        internal static Point[] Hull(Point3D[] marks)
        {
            Point[] sorted = marks.Select(p => new Point(p.X, p.Y)).Distinct().OrderBy(p => p.X).ThenBy(p => p.Y).ToArray();
            var hull = new List<Point>();
            foreach (IEnumerable<Point> half in new[] { sorted.AsEnumerable(), sorted.Reverse() })
            {
                int start = hull.Count;
                foreach (Point point in half)
                {
                    while (hull.Count >= start + 2 && Vector.CrossProduct(hull[hull.Count - 1] - hull[hull.Count - 2],
                        point - hull[hull.Count - 1]) <= 0)
                        hull.RemoveAt(hull.Count - 1);
                    hull.Add(point);
                }
                hull.RemoveAt(hull.Count - 1);
            }
            if (hull.Count < 3)
                throw new InvalidOperationException("圆点无法形成有效的板内区域。");
            return hull.ToArray();
        }

        /// <summary>使用固定内参投影同一批已匹配的描述文件圆点，计算各圆点的二维欧氏偏差。</summary>
        /// <param name="board">包含对应圆点的板坐标和标定像素坐标。</param>
        /// <param name="toCamera">待评估的板到相机刚体矩阵，平移为米。</param>
        /// <param name="intrinsics">借用相机的固定 HALCON 内参。</param>
        /// <returns>按观测点顺序的像素偏差。圆点投影无效时抛出异常。</returns>
        internal static double[] Reprojection(RefinementBoard board, Matrix3D toCamera, HTuple intrinsics)
        {
            Point3D[] local = board.Marks.Select(toCamera.Transform).ToArray();
            if (local.Any(point => !(point.Z > 0)))
                throw new InvalidOperationException("当前外参把用于验证的圆点投影到了相机背面。");
            using (var x = new HTuple(local.Select(point => point.X).ToArray()))
            using (var y = new HTuple(local.Select(point => point.Y).ToArray()))
            using (var z = new HTuple(local.Select(point => point.Z).ToArray()))
            {
                HOperatorSet.Project3dPoint(x, y, z, intrinsics, out HTuple rows, out HTuple columns);
                using (rows)
                using (columns)
                {
                    double[] r = rows.DArr, c = columns.DArr;
                    double[] values = r.Select((row, i) => (new Vector(row - board.Rows[i], c[i] - board.Columns[i])).Length).ToArray();
                    if (values.Any(value => double.IsNaN(value) || double.IsInfinity(value)))
                        throw new InvalidOperationException("圆点重投影产生了非有限像素坐标。");
                    return values;
                }
            }
        }

        /// <summary>计算非空距离数组的均方根，保持原始单位。</summary>
        /// <param name="values">待统计的有限、非空距离序列。</param>
        /// <returns>非负均方根。</returns>
        internal static double Rms(IEnumerable<double> values) => Math.Sqrt(values.Average(value => value * value));

        /// <summary>读入单帧、校验清单尺寸，按标定方向做镜像并转换为字节灰度。</summary>
        /// <param name="path">待处理的 PNG 路径。</param>
        /// <param name="frame">源图像尺寸与相对标定坐标轴的翻转信息。</param>
        /// <returns>字节灰度 HALCON 图像，由调用方释放。</returns>
        /// <exception cref="InvalidOperationException">尺寸与清单不一致或图像通道数不支持。</exception>
        private static HImage OpenFrame(string path, (string Serial, int Width, int Height, int X, int Y, bool FlipX, bool FlipY) frame)
        {
            using (var source = new HImage(path))
            {
                source.GetImageSize(out int width, out int height);
                if (width != frame.Width || height != frame.Height)
                    throw new InvalidOperationException($"帧尺寸 {width}×{height} 与清单 {frame.Width}×{frame.Height} 不同。");
                int channels = source.CountChannels();
                if (channels != 1 && channels != 3)
                    throw new InvalidOperationException("微调图像须为单通道灰度或三通道 RGB。");
                using (HImage gray = channels == 3 ? source.Rgb1ToGray() : null)
                using (HImage horizontal = frame.FlipX ? (gray ?? source).MirrorImage("column") : null)
                using (HImage vertical = frame.FlipY ? (horizontal ?? gray ?? source).MirrorImage("row") : null)
                {
                    HImage image = vertical ?? horizontal ?? gray ?? source;
                    return image.GetImageType() == "byte" ? image.CopyImage() : image.ScaleImageMax();
                }
            }
        }
    }
}
