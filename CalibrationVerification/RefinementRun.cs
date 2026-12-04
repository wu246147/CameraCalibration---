using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Text;
using System.Windows.Media.Media3D;
using HalconDotNet;

namespace CalibrationVerification
{
    /// <summary>
    /// 一次微调产生的候选矩阵、分组统计和留出对比。相机按加载顺序存放，
    /// 所有矩阵平移为米。结果构造后只读，可由后台线程传给 WPF；不持有 HALCON 句柄。
    /// </summary>
    internal sealed class RefinementRun
    {
        /// <summary>原外参和候选外参，均把各路相机坐标变换到参考相机。</summary>
        internal Matrix3D[] Original { get; }
        internal Matrix3D[] Candidate { get; }

        /// <summary>供用户查看的摘要与可供表格导入的分组指标。</summary>
        internal string Report { get; }
        internal string Csv { get; }

        /// <summary>用于界面逐组查看的留出点，含板区轮廓和前后矩阵。坐标单位为米。</summary>
        internal IReadOnlyList<(string Label, PlaneSample Sample, Point3D[] Outline, Matrix3D Before, Matrix3D After)> Views { get; }

        /// <summary>合格的独立留出摆位数。至少两个才开放候选导出。</summary>
        internal int HoldoutCount { get; }

        /// <summary>建立即时显示和导出均可使用的只读结果快照。</summary>
        /// <param name="original">逐相机的原外参。</param>
        /// <param name="candidate">同一顺序和方向的候选外参。</param>
        /// <param name="report">中文报告正文，包含数据来源和单位。</param>
        /// <param name="csv">逐组和汇总指标，逗号分隔。</param>
        /// <param name="views">留出点与板面轮廓，构造后由调用方保持内容不变。</param>
        /// <param name="holdoutCount">参与独立评价的摆位组数。</param>
        private RefinementRun(Matrix3D[] original, Matrix3D[] candidate, string report, string csv,
            IReadOnlyList<(string Label, PlaneSample Sample, Point3D[] Outline, Matrix3D Before, Matrix3D After)> views,
            int holdoutCount)
        {
            Original = original;
            Candidate = candidate;
            Report = report;
            Csv = csv;
            Views = views;
            HoldoutCount = holdoutCount;
        }

        /// <summary>
        /// 从图像批次读取各路板与光条。用参考相机的独立板姿态构造平面，只将 fit 组交给优化器。
        /// 对各组同一批激光像素和圆点分别评价原外参与候选；任何无效组均报告具体组号、路径和相机。
        /// </summary>
        /// <param name="root">包含微调摆位目录的批次根路径。</param>
        /// <param name="descriptor">与整个批次实际使用的圆点板匹配的 HALCON 描述文件路径。</param>
        /// <param name="cameras">已加载并按相机编号升序排列的相机；处理期间保持配置和 HALCON 元组有效。</param>
        /// <param name="referenceId">从参数文件名确定、且在本组内唯一的参考相机编号。</param>
        /// <param name="settings">验证窗口的 LinesGauss 高斯尺度、低高阈值及最少轮廓点数。</param>
        /// <returns>全部相机的候选变换和可审查的验证结果。</returns>
        /// <exception cref="IOException">图像组配对、圆点检测或激光重建失败。</exception>
        /// <exception cref="InvalidOperationException">初值、拟合几何或留出摆位不足以支持验证。</exception>
        internal static RefinementRun Execute(string root, string descriptor, VerificationCamera[] cameras, int referenceId,
            (double Sigma, double Low, double High, int Minimum) settings)
        {
            RefinementGroup[] groups = RefinementFiles.Load(root, cameras);
            if (groups.Count(group => !group.Holdout) < 4)
                throw new InvalidOperationException("至少需要四个标为 fit 的拟合摆位。");
            int reference = Array.FindIndex(cameras, camera => camera.Id == referenceId);
            Matrix3D[] initial = cameras.Select(camera => RefinementObservations.FromHalcon(camera.CameraToReference)).ToArray();
            if (reference < 0 ||
                new[] { new Point3D(), new Point3D(1, 0, 0), new Point3D(0, 1, 0), new Point3D(0, 0, 1) }
                .Any(point => (initial[reference].Transform(point) - point).Length > 1e-7))
                throw new InvalidOperationException($"参考相机 Cam{referenceId} 的外参须为单位变换。");

            var boards = new RefinementBoard[groups.Length, cameras.Length];
            var samples = new PlaneSample[groups.Length, cameras.Length];
            for (int g = 0; g < groups.Length; g++)
            {
                for (int c = 0; c < cameras.Length; c++)
                {
                    VerificationCamera camera = cameras[c];
                    try
                    {
                        boards[g, c] = RefinementObservations.FindBoard(
                            RefinementFiles.ImagePath(groups[g].DirectoryPath, camera.Id, false), descriptor, camera, groups[g].Frames[c]);
                    }
                    catch (Exception error) when (error is HalconException || error is InvalidOperationException || error is IOException)
                    {
                        throw new IOException($"组 {groups[g].Number} / {camera.Name} 圆点板定位失败。{error.Message}", error);
                    }
                }
                for (int c = 0; c < cameras.Length; c++)
                {
                    VerificationCamera camera = cameras[c];
                    CheckBoardAxes(boards[g, reference].ToCamera, boards[g, c].ToCamera * initial[c],
                        groups[g].Number, camera.Name);
                    try
                    {
                        Point3D[] points = RefinementObservations.ReadLaser(
                            RefinementFiles.ImagePath(groups[g].DirectoryPath, camera.Id, true), camera, groups[g].Frames[c], boards[g, c], settings);
                        samples[g, c] = new PlaneSample(boards[g, reference].ToCamera, points);
                    }
                    catch (Exception error) when (error is HalconException || error is InvalidOperationException || error is IOException)
                    {
                        throw new IOException($"组 {groups[g].Number} / {camera.Name} 激光重建失败。{error.Message}", error);
                    }
                }
            }

            int[] held = Enumerable.Range(0, groups.Length).Where(i => groups[i].Holdout).ToArray();
            foreach (int g in held)
            {
                for (int other = 0; other < g; other++)
                    CheckDistinctPose(groups[g], samples[g, reference], groups[other], samples[other, reference]);
                for (int other = g + 1; other < groups.Length; other++)
                    if (!groups[other].Holdout)
                        CheckDistinctPose(groups[g], samples[g, reference], groups[other], samples[other, reference]);
            }

            var candidate = (Matrix3D[])initial.Clone();
            for (int c = 0; c < cameras.Length; c++)
            {
                if (c == reference)
                    continue;
                try
                {
                    candidate[c] = RefinementSolver.Fit(initial[c], Enumerable.Range(0, groups.Length)
                        .Where(g => !groups[g].Holdout).Select(g => samples[g, c]).ToArray());
                }
                catch (InvalidOperationException error)
                {
                    throw new InvalidOperationException($"{cameras[c].Name} 无法拟合。{error.Message}", error);
                }
            }

            var views = new List<(string Label, PlaneSample Sample, Point3D[] Outline, Matrix3D Before, Matrix3D After)>();
            var csv = new StringBuilder("group,split,camera,version,laser_count,bias_mm,rms_mm,p95_abs_mm,mark_count,reproj_rms_px,reproj_p95_px");
            csv.AppendLine();
            var report = new StringBuilder();
            report.AppendLine(groups[0].Synthetic ? "数据来源为合成图像，仅验证软件计算与导出。" :
                "数据来源为采集图像。本报告提供候选比较，现场验收使用生产中心线回放及现场精度标准。");
            report.AppendLine($"参考相机 Cam{referenceId}。拟合 {groups.Length - held.Length} 组，独立留出 {held.Length} 组。");
            if (held.Length < 2)
                report.AppendLine("独立留出不足两组，当前批次不能导出候选外参。");
            report.AppendLine("下列对比依次为原外参与候选。点面偏差沿参考板正 Z 法向，RMS 与 P95 以毫米表示。");
            report.AppendLine("圆点重投影使用同一参考板位姿，分别逆变换到各路相机；像素误差为二维距离。");
            report.AppendLine();
            for (int c = 0; c < cameras.Length; c++)
            {
                var beforeMm = new List<double>();
                var afterMm = new List<double>();
                var beforePx = new List<double>();
                var afterPx = new List<double>();
                Matrix3D refToOriginal = initial[c], refToCandidate = candidate[c];
                refToOriginal.Invert();
                refToCandidate.Invert();
                for (int g = 0; g < groups.Length; g++)
                {
                    PlaneSample sample = samples[g, c];
                    RefinementBoard board = boards[g, c];
                    Matrix3D boardToReference = boards[g, reference].ToCamera;
                    double[] before = sample.Points.Select(point => 1000 * sample.Distance(initial[c].Transform(point))).ToArray();
                    double[] after = sample.Points.Select(point => 1000 * sample.Distance(candidate[c].Transform(point))).ToArray();
                    double[] original2D = RefinementObservations.Reprojection(board, boardToReference * refToOriginal, cameras[c].Intrinsics);
                    double[] candidate2D = RefinementObservations.Reprojection(board, boardToReference * refToCandidate, cameras[c].Intrinsics);
                    string split = groups[g].Holdout ? "holdout" : "fit";
                    string groupId = groups[g].Number.ToString(CultureInfo.InvariantCulture);
                    AppendMetrics(csv, groupId, split, cameras[c].Id, "original", before, original2D);
                    AppendMetrics(csv, groupId, split, cameras[c].Id, "candidate", after, candidate2D);
                    if (!groups[g].Holdout)
                        continue;
                    beforeMm.AddRange(before);
                    afterMm.AddRange(after);
                    beforePx.AddRange(original2D);
                    afterPx.AddRange(candidate2D);
                    string label = $"留出组 {groupId} / {cameras[c].Name}";
                    Point3D[] outline = RefinementObservations.Hull(boards[g, reference].Marks)
                        .Select(p => boardToReference.Transform(new Point3D(p.X, p.Y, 0))).ToArray();
                    views.Add((label, sample, outline, initial[c], candidate[c]));
                    AppendComparison(report, label, before, after, original2D, candidate2D);
                }
                if (held.Length != 0)
                {
                    AppendMetrics(csv, "all", "holdout", cameras[c].Id, "original", beforeMm, beforePx);
                    AppendMetrics(csv, "all", "holdout", cameras[c].Id, "candidate", afterMm, afterPx);
                    AppendComparison(report, $"{cameras[c].Name} 留出汇总（按点统计）", beforeMm, afterMm, beforePx, afterPx);
                    if (c != reference && (RefinementObservations.Rms(afterMm) > RefinementObservations.Rms(beforeMm) ||
                        RefinementObservations.Rms(afterPx) > RefinementObservations.Rms(beforePx)))
                        report.AppendLine("至少一项留出 RMS 增大，请核查逐组误差及生产回放。");
                }
            }
            report.AppendLine().AppendLine($"图像批次 {root}").AppendLine($"板描述 {descriptor}");
            report.AppendLine(FormattableString.Invariant(
                $"LinesGauss σ={settings.Sigma}，低阈值={settings.Low}，高阈值={settings.High}，最短线段={settings.Minimum}。"));
            report.AppendLine("筛选使用各路圆点凸包内的光条像素，原外参与候选共享样本。拟合按摆位等权，Huber 阈值 0.5 mm。");
            report.AppendLine("外参方向为本机到参考相机，平移为米；采用支点处的轴角左增量，随后加参考系平移。文件中的欧拉角按 HALCON 位姿类型读取。");
            foreach (RefinementGroup group in groups)
                report.AppendLine($"组 {group.Number} / {(group.Holdout ? "留出" : "拟合")} / {group.DirectoryPath}");
            for (int c = 0; c < cameras.Length; c++)
                report.AppendLine($"{cameras[c].Name}（{groups[0].Frames[c].Serial}）内参 {cameras[c].IntrinsicPath}；外参 {cameras[c].ExtrinsicPath}；光平面 {cameras[c].LightPath}");
            return new RefinementRun(initial, candidate, report.ToString(), csv.ToString(), views.AsReadOnly(), held.Length);
        }

        /// <summary>
        /// 核对圆点板坐标轴是否与参考相机的独立识别一致。方形板的圆点排列具有对称性，
        /// 标识角识别错误时单机重投影仍可能很小，但两机对应的圆点编号会错位。
        /// </summary>
        /// <param name="reference">由参考相机独立获得的板到参考系矩阵。</param>
        /// <param name="observed">本机圆点板独立位姿经原外参变换后的板到参考系矩阵。</param>
        /// <param name="group">图像组编号，用于定位错误。</param>
        /// <param name="camera">当前被检查相机的显示名称。</param>
        /// <exception cref="InvalidOperationException">任何一个板面轴与参考相差超过 45 度，圆点跨机对应无法确认。</exception>
        private static void CheckBoardAxes(Matrix3D reference, Matrix3D observed, int group, string camera)
        {
            double threshold = Math.Sqrt(0.5);
            var x = new Vector3D(1, 0, 0);
            var y = new Vector3D(0, 1, 0);
            if (Vector3D.DotProduct(reference.Transform(x), observed.Transform(x)) < threshold ||
                Vector3D.DotProduct(reference.Transform(y), observed.Transform(y)) < threshold)
                throw new InvalidOperationException($"组 {group} / {camera} 的圆点板坐标方向与参考相机不一致，请检查标识角、像素方向及初始外参。");
        }

        /// <summary>比较独立检测得到的参考板位置和法向，阻止近似重复的留出摆位。</summary>
        /// <param name="held">用于独立评价的第一组。</param>
        /// <param name="first">第一组参考板面，位置为米，法向是单位向量。</param>
        /// <param name="other">与第一组不同编号的摆位，用于错误定位。</param>
        /// <param name="second">第二组参考板面，使用同一参考坐标系。</param>
        /// <exception cref="InvalidOperationException">两组板原点相差小于 2 毫米且法向夹角小于 0.5 度。</exception>
        private static void CheckDistinctPose(RefinementGroup held, PlaneSample first, RefinementGroup other, PlaneSample second)
        {
            if ((first.Origin - second.Origin).Length < 0.002 &&
                Math.Abs(Vector3D.DotProduct(first.Normal, second.Normal)) > Math.Cos(Math.PI / 360))
                throw new InvalidOperationException($"留出组 {held.Number} 与组 {other.Number} 的独立板姿态近似重复。");
        }

        /// <summary>按不依赖系统区域设置的数值格式写入一行统计，P95 使用最近秩定义。</summary>
        /// <param name="csv">用于追加统计数据的结果缓冲区。</param>
        /// <param name="group">摆位编号或 all 汇总标记。</param>
        /// <param name="split">fit 或 holdout。</param>
        /// <param name="camera">正整数相机编号。</param>
        /// <param name="version">original 或 candidate。</param>
        /// <param name="mm">非空有符号点面距离，单位为毫米。</param>
        /// <param name="px">非空圆点重投影距离，单位为像素。</param>
        private static void AppendMetrics(StringBuilder csv, string group, string split, int camera, string version,
            IReadOnlyCollection<double> mm, IReadOnlyCollection<double> px)
        {
            csv.AppendLine(FormattableString.Invariant(
                $"{group},{split},{camera},{version},{mm.Count},{mm.Average():F6},{RefinementObservations.Rms(mm):F6},{P95(mm):F6},{px.Count},{RefinementObservations.Rms(px):F6},{P95(px):F6}"));
        }

        /// <summary>向中文报告追加一组或汇总的距离与重投影指标。</summary>
        /// <param name="report">中文报告缓冲区。</param>
        /// <param name="label">用户可识别的组号与相机名，或相机汇总名称。</param>
        /// <param name="before">原外参的非空有符号点面距离，单位为毫米。</param>
        /// <param name="after">与原外参逐项对应的候选距离，单位为毫米。</param>
        /// <param name="original2D">原外参的非空重投影误差，单位为像素。</param>
        /// <param name="candidate2D">跟踪相同圆点的候选重投影误差，单位为像素。</param>
        private static void AppendComparison(StringBuilder report, string label, IReadOnlyCollection<double> before,
            IReadOnlyCollection<double> after, IReadOnlyCollection<double> original2D, IReadOnlyCollection<double> candidate2D)
        {
            report.AppendLine($"{label}（{before.Count} 点）");
            report.AppendLine($"  点面偏差 {before.Average():F3} → {after.Average():F3} mm，" +
                $"RMS {RefinementObservations.Rms(before):F3} → {RefinementObservations.Rms(after):F3} mm，P95 {P95(before):F3} → {P95(after):F3} mm");
            report.AppendLine($"  圆点 RMS {RefinementObservations.Rms(original2D):F3} → {RefinementObservations.Rms(candidate2D):F3} px，" +
                $"P95 {P95(original2D):F3} → {P95(candidate2D):F3} px");
        }

        /// <summary>用最近秩计算绝对距离的 95 分位。</summary>
        /// <param name="values">非空距离序列，单位由调用方决定。</param>
        /// <returns>绝对距离分位值，保持输入单位。</returns>
        private static double P95(IReadOnlyCollection<double> values) =>
            values.Select(Math.Abs).OrderBy(value => value).ElementAt((int)Math.Ceiling(0.95 * values.Count) - 1);

        /// <summary>将候选、配套内参和光平面、原外参快照及报告一起发布到一个新的结果目录。</summary>
        /// <param name="parent">用户为新结果选定的父目录。</param>
        /// <param name="cameras">求解时使用的相机配置，顺序必须与结果矩阵一致，保存时保持元组有效。</param>
        /// <param name="referenceId">当前批次参考相机 ID，用于生成 CamInCamN.dat 的文件名。</param>
        /// <returns>可用作验证参数根目录的完整候选目录。</returns>
        /// <exception cref="InvalidOperationException">留出摆位不足两组。</exception>
        /// <exception cref="IOException">无法创建或写入独立批次。</exception>
        internal string Export(string parent, VerificationCamera[] cameras, int referenceId)
        {
            if (HoldoutCount < 2)
                throw new InvalidOperationException("候选导出至少需要两组独立留出摆位。");
            string name = $"激光外参候选-{DateTime.Now:yyyyMMdd-HHmmss}-{Guid.NewGuid().ToString("N").Substring(0, 8)}";
            return RefinementFiles.Publish(parent, name, staging =>
            {
                string fileName = $"CamInCam{referenceId.ToString(CultureInfo.InvariantCulture)}.dat";
                for (int i = 0; i < cameras.Length; i++)
                {
                    VerificationCamera camera = cameras[i];
                    string folder = Directory.CreateDirectory(Path.Combine(staging, camera.Name)).FullName;
                    string original = Directory.CreateDirectory(Path.Combine(staging, "原外参", camera.Name)).FullName;
                    HOperatorSet.WriteCamPar(camera.Intrinsics, Path.Combine(folder, "camparam.cal"));
                    HOperatorSet.WritePose(camera.LightPose, Path.Combine(folder, "LightInCam.dat"));
                    using (HTuple pose = RefinementObservations.ToPose(Candidate[i]))
                        HOperatorSet.WritePose(pose, Path.Combine(folder, fileName));
                    using (HTuple pose = RefinementObservations.ToPose(Original[i]))
                        HOperatorSet.WritePose(pose, Path.Combine(original, fileName));
                }
                File.WriteAllText(Path.Combine(staging, "验证报告.txt"), Report, Encoding.UTF8);
                File.WriteAllText(Path.Combine(staging, "分组误差.csv"), Csv, Encoding.UTF8);
            });
        }
    }
}
