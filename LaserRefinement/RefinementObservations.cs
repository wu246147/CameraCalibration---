using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Windows;
using System.Windows.Media.Media3D;
using HalconDotNet;
using CalibrationVerification;

namespace MultiCameraCalibration.LaserRefinement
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
    /// 单路激光重建的托管结果。有效总数是抽样前在板区内且求交有效的点数，样本坐标位于本机相机坐标系。
    /// 各阶段计数用于预览和拟合告警，构建后保持不变，不持有 HALCON 对象。
    /// </summary>
    internal sealed class RefinementLaser
    {
        /// <summary>实际交给拟合器的板内样本，平移坐标单位为米。</summary>
        internal Point3D[] Points { get; }

        /// <summary>均匀抽样前的有效三维点数，用于判断观测是否足够。</summary>
        internal int ValidCount { get; }

        /// <summary>从全图提取、短线筛选到板区和有效求交的点数说明。</summary>
        internal string Summary { get; }

        /// <summary>保存每个筛选阶段的计数及抽样后的三维点，拟合与预览共用同一组统计。</summary>
        /// <param name="points">抽样后的板内三维点，构建后由调用方保持内容不变。</param>
        /// <param name="detected">全图亮线轮廓的原始点数。</param>
        /// <param name="longEnough">属于符合线段长度条件的轮廓的点数。</param>
        /// <param name="insideBoard">在线段长度筛选后与板面正向相交且落在有效板区内的点数。</param>
        /// <param name="validCount">最终与光平面求交有效的原始点数，尚未抽样。</param>
        internal RefinementLaser(Point3D[] points, int detected, int longEnough, int insideBoard, int validCount)
        {
            Points = points;
            ValidCount = validCount;
            Summary = $"全图 {detected} 点，长度筛选后 {longEnough} 点，板区内 {insideBoard} 点，三维有效 {validCount} 点。";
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

        /// <summary>每组每路参与拟合或留出验证所需的有效三维点数下限。</summary>
        internal const int MinimumPoints = 20;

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

        /// <summary>在已按标定方向整理的灰度图上定位圆点板，采图预览和离线拟合共用这套检测。</summary>
        /// <param name="image">由调用方持有的字节灰度图，未补入 ROI 偏移，处理期间保持有效。</param>
        /// <param name="descriptor">平面圆点板的 HALCON 描述文件路径。</param>
        /// <param name="camera">借用的当前相机固定内参。</param>
        /// <param name="offsetX">实际 ROI 在标定像素中的起始列，单位为像素。</param>
        /// <param name="offsetY">实际 ROI 在标定像素中的起始行，单位为像素。</param>
        /// <returns>同时包含本机板位姿和完整标定像素圆点位置的观测。</returns>
        /// <exception cref="InvalidOperationException">投影类型、圆点数量、板坐标或重投影 RMS 无法支持板定位。</exception>
        /// <exception cref="HalconException">描述文件或图像无法完成板检测。</exception>
        internal static RefinementBoard FindBoard(HImage image, string descriptor, VerificationCamera camera,
            int offsetX, int offsetY)
        {
            string modelName = camera.Intrinsics[0].S;
            // 物方远心投影无法由单张平面照片恢复光轴方向平移，仅像方远心的模型仍属物方透视。
            if (modelName.Contains("telecentric") && !modelName.Contains("_image_side_telecentric_"))
                throw new InvalidOperationException("物方远心相机无法由单张圆点图独立确定板面深度，当前微调流程需要物方透视相机。");
            image.GetImageSize(out int width, out int height);
            int length = camera.Intrinsics.Length;
            using (var fields = new HTuple(new[] { length - 4, length - 3 }))
            using (var values = new HTuple(new[] { camera.Intrinsics[length - 4].D - offsetX, camera.Intrinsics[length - 3].D - offsetY }))
            using (HTuple centered = camera.Intrinsics.TupleReplace(fields, values))
            using (var sizeFields = new HTuple(new[] { length - 2, length - 1 }))
            using (var size = new HTuple(new[] { width, height }))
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
                        using (HTuple fullRows = rows + offsetY)
                        using (HTuple fullColumns = columns + offsetX)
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
        /// 将亚像素亮线与独立定位的本机板面求交，先按有效板区筛选，
        /// 再在已验收光平面求交并转到本机相机坐标。筛选与待估外参无关，留出评价复用同一点集。
        /// </summary>
        /// <param name="lines">从已按标定方向整理的激光灰度图提取的轮廓，调用期间借用。</param>
        /// <param name="camera">提供固定内参及光平面，处理期间不得释放。</param>
        /// <param name="offsetX">取像窗口的起始列，单位为标定像素。</param>
        /// <param name="offsetY">取像窗口的起始行，单位为标定像素。</param>
        /// <param name="board">同机同摆位的圆点板观测，用于排除板外反光。</param>
        /// <param name="region">有效板区的逆时针凸多边形，单位为板坐标米。预览与拟合使用同一个区域。</param>
        /// <param name="minimum">允许参加板区筛选的轮廓最少像素点数。</param>
        /// <returns>筛选统计和本机相机坐标中的板内样本，坐标单位为米。点数不足时仍返回统计。</returns>
        internal static RefinementLaser ReadLaser(HXLDCont lines, VerificationCamera camera, int offsetX, int offsetY,
            RefinementBoard board, Point[] region, int minimum)
        {
            Matrix3D lightToLocal = FromHalcon(camera.LightToCamera);
            var points = new List<Point3D>();
            int detected = 0, longEnough = 0, insideBoard = 0;
            using (HTuple boardPose = ToPose(board.ToCamera))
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
                            if (rows.Length < minimum)
                                continue;
                            longEnough += rows.Length;
                            using (HTuple fullRows = rows + offsetY)
                            using (HTuple fullColumns = columns + offsetX)
                            {
                                LaserProjection.IntersectPlane(camera.Intrinsics, boardPose, fullRows, fullColumns,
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
                                            IsInside(region, point))
                                        {
                                            chosenRows.Add(r[j]);
                                            chosenColumns.Add(c[j]);
                                        }
                                    }
                                    insideBoard += chosenRows.Count;
                                    if (chosenRows.Count == 0)
                                        continue;
                                    using (var rp = new HTuple(chosenRows.ToArray()))
                                    using (var cp = new HTuple(chosenColumns.ToArray()))
                                    {
                                        LaserProjection.IntersectPlane(camera.Intrinsics, camera.LightPose, rp, cp,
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
            Point3D[] samples = points.Count <= MaximumPoints ? points.ToArray() : Enumerable.Range(0, MaximumPoints)
                .Select(i => points[(int)((long)i * (points.Count - 1) / (MaximumPoints - 1))]).ToArray();
            return new RefinementLaser(samples, detected, longEnough, insideBoard, points.Count);
        }

        /// <summary>读取标准矩形 HALCON 标定板描述里的黑框内侧白区。只使用明确记录的黑框尺寸，不按圆点间距推测板边。</summary>
        /// <param name="descriptor">板描述文件路径。缺失、非标准矩形格式或白区尺寸无效时使用圆点凸包。</param>
        /// <returns>逆时针排列的四个白区角点，单位为板坐标米。无法确认白区时返回空。</returns>
        internal static Point[] ReadWhiteRegion(string descriptor)
        {
            if (!File.Exists(descriptor))
                return null;
            string[] lines = File.ReadAllLines(descriptor);
            if (!lines.Any(line => line.Trim() == "# Plate Description Version 2"))
                return null;

            var fields = lines.Select(line => line.Split((char[])null, StringSplitOptions.RemoveEmptyEntries)).ToArray();
            string[][] borders = fields.Where(tokens => tokens.Length != 0 && tokens[0] == "i").ToArray();
            string[][] widths = fields.Where(tokens => tokens.Length != 0 && tokens[0] == "w").ToArray();
            if (borders.Length != 1 || borders[0].Length != 5 || widths.Length != 1 || widths[0].Length != 2 ||
                !TryReadLength(borders[0][1], out double minX) || !TryReadLength(borders[0][2], out double maxY) ||
                !TryReadLength(borders[0][3], out double maxX) || !TryReadLength(borders[0][4], out double minY) ||
                !TryReadLength(widths[0][1], out double width) || width <= 0)
                return null;

            // i 记录黑框外沿，w 记录黑框宽度。向内扣除黑框后仅保留平整的板面白区。
            minX += width;
            maxX -= width;
            minY += width;
            maxY -= width;
            if (!(minX < maxX && minY < maxY))
                return null;
            return new[] { new Point(minX, minY), new Point(maxX, minY), new Point(maxX, maxY), new Point(minX, maxY) };
        }

        /// <summary>按标定文件的小数格式读取有限的板坐标或框宽，单位为米。</summary>
        /// <param name="text">标定文件中以英文小数点记录的单个字段。</param>
        /// <param name="value">解析成功时接收板坐标或框宽。</param>
        /// <returns>字段可解析且数值有限时为真。</returns>
        private static bool TryReadLength(string text, out double value) =>
            double.TryParse(text, NumberStyles.Float, CultureInfo.InvariantCulture, out value) &&
            !double.IsNaN(value) && !double.IsInfinity(value);

        /// <summary>选择与独立定位的圆点分布相容的白区。描述中没有可信白区时沿用实测圆点凸包。</summary>
        /// <param name="board">用当前相机独立定位的平面圆点板。</param>
        /// <param name="whiteRegion">已读取的标准白区，可以为空。</param>
        /// <returns>实际用于预览和拟合筛选的凸板区。</returns>
        internal static Point[] SelectBoardRegion(RefinementBoard board, Point[] whiteRegion) =>
            whiteRegion != null && board.Marks.All(mark => IsInside(whiteRegion, new Point(mark.X, mark.Y)))
                ? whiteRegion : Hull(board.Marks);

        /// <summary>以同向边叉积判定点是否位于有序凸多边形内，边界点计入板区。</summary>
        /// <param name="polygon">逆时针排列的凸多边形顶点。</param>
        /// <param name="point">与多边形使用相同板坐标的查询点。</param>
        /// <returns>点位于板区内或边界时为真。</returns>
        private static bool IsInside(Point[] polygon, Point point)
        {
            for (int index = 0; index < polygon.Length; index++)
            {
                Point first = polygon[index], next = polygon[(index + 1) % polygon.Length];
                if (!(Vector.CrossProduct(next - first, point - first) >= 0))
                    return false;
            }
            return true;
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

        /// <summary>转换并复制灰度图，以相同的像素规范供采图预览、板定位和激光检测使用。</summary>
        /// <param name="source">借用的单通道灰度或三通道 RGB 图像，调用期间不得释放。</param>
        /// <param name="flipX">源列坐标需要转换到标定方向时为真，在线采集默认已对齐。</param>
        /// <param name="flipY">源行坐标需要转换到标定方向时为真，在线采集默认已对齐。</param>
        /// <returns>独立的字节灰度 HALCON 图像，由调用方释放。</returns>
        /// <exception cref="InvalidOperationException">源图像通道数不支持。</exception>
        internal static HImage PrepareFrame(HImage source, bool flipX = false, bool flipY = false)
        {
            int channels = source.CountChannels();
            if (channels != 1 && channels != 3)
                throw new InvalidOperationException("微调图像须为单通道灰度或三通道 RGB。");
            using (HImage gray = channels == 3 ? source.Rgb1ToGray() : null)
            using (HImage horizontal = flipX ? (gray ?? source).MirrorImage("column") : null)
            using (HImage vertical = flipY ? (horizontal ?? gray ?? source).MirrorImage("row") : null)
            {
                HImage image = vertical ?? horizontal ?? gray ?? source;
                return image.GetImageType() == "byte" ? image.CopyImage() : image.ScaleImageMax();
            }
        }
    }
}
