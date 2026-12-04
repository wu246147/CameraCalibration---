using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using HalconDotNet;

namespace MultiCameraCalibration
{
    /// <summary>
    /// 保存同一摆位采集或按同名文件配对导入的图像。图像按固定相机索引排列，缺图相机仍占用原索引，
    /// 以空引用表示。本组负责已有图像的释放，访问图像期间调用方不得并发移除或释放本组。
    /// </summary>
    internal sealed class ImageGroup : IDisposable
    {
        /// <summary>会话内唯一的采集组编号，用于界面、错误定位和存盘。</summary>
        public readonly int Number;

        /// <summary>图像引用按相机 ID 升序排列，由本组持有。未取得图像的相机对应项为空。</summary>
        public readonly HImage[] Images;

        /// <summary>
        /// 接管同一摆位的 HALCON 图像，使已有图像及其相机索引与本组编号共同进入会话。
        /// </summary>
        /// <param name="number">会话内唯一的正整数图像组编号。</param>
        /// <param name="images">与当前相机配置等长，至少有一张图。允许空项，调用后由本组释放已有图像。</param>
        public ImageGroup(int number, HImage[] images)
        {
            Number = number;
            Images = images;
        }

        /// <summary>
        /// 释放本组已有的 HALCON 图像，跳过缺图相机。先结束预览、写盘或标定，再调用此方法。
        /// </summary>
        public void Dispose()
        {
            foreach (HImage image in Images)
                image?.Dispose();
        }
    }

    /// <summary>
    /// 表示单张图像上用于预览的标定点和标定板坐标轴投影。各行列数组一一对应，
    /// 坐标轴的三个元素依次为原点、X 轴端点和 Y 轴端点，坐标单位均为像素。
    /// </summary>
    internal sealed class Observation
    {
        /// <summary>检测出的标定点行坐标，单位为像素。</summary>
        public readonly double[] Rows;

        /// <summary>检测出的标定点列坐标，单位为像素。</summary>
        public readonly double[] Columns;

        /// <summary>标定板原点、X 轴端点及 Y 轴端点的行坐标，单位为像素。</summary>
        public readonly double[] AxisRows;

        /// <summary>标定板原点、X 轴端点及 Y 轴端点的列坐标，单位为像素。</summary>
        public readonly double[] AxisColumns;

        /// <summary>
        /// 保存从 HALCON 模型中提取的预览数据，使界面在模型释放后仍可显示标记和坐标轴。
        /// </summary>
        /// <param name="rows">标定点的像素行坐标，尺寸与列坐标相同。</param>
        /// <param name="columns">标定点的像素列坐标，尺寸与行坐标相同。</param>
        /// <param name="axisRows">原点、X 轴和 Y 轴端点三个像素行坐标。</param>
        /// <param name="axisColumns">原点、X 轴和 Y 轴端点三个像素列坐标。</param>
        public Observation(double[] rows, double[] columns, double[] axisRows, double[] axisColumns)
        {
            Rows = rows;
            Columns = columns;
            AxisRows = axisRows;
            AxisColumns = axisColumns;
        }
    }

    /// <summary>
    /// 保存同一摆位逐相机的检测结论。索引与会话的相机顺序一致，成功项用于预览和联合标定，
    /// 缺图或检测失败均记录原因。至少两台相机检测成功时，本组可提供共视约束。
    /// </summary>
    internal sealed class GroupInspection
    {
        /// <summary>逐相机的预览点及坐标轴，未通过检测的相机对应项为空。</summary>
        public readonly Observation[] Observations;

        /// <summary>逐相机的缺图提示或检测失败原因，检测通过的相机对应项为空。</summary>
        public readonly string[] Errors;

        /// <summary>本组成功定位标定板的相机数，用于判断能否提供共视约束。</summary>
        public int UsableCameraCount { get; }

        /// <summary>至少两台相机均成功定位同一摆位的标定板时为真。</summary>
        public bool IsEligible => UsableCameraCount >= 2;

        /// <summary>
        /// 保存本轮逐相机的检测结果，并从成功观测计数判断摆位能否提供共视约束。
        /// </summary>
        /// <param name="observations">按相机索引排列的观测，缺图或检测失败项为空。构造后不得改动。</param>
        /// <param name="errors">与观测逐项对应的错误原因，成功项为空。构造后不得改动。</param>
        public GroupInspection(Observation[] observations, string[] errors)
        {
            Observations = observations;
            Errors = errors;
            UsableCameraCount = observations.Count(observation => observation != null);
        }
    }

    /// <summary>
    /// 持有一次标定的误差、外参、三维预览数据及本轮优化得到的可选内参。
    /// 内外参按同一个相机 ID 升序排列，每个位姿把对应相机坐标中的点变换到参考相机坐标。
    /// 界面和导出操作按顺序借用本结果，结束后由持有者释放其中的 HALCON 元组。
    /// </summary>
    internal sealed class CalibrationResult : IDisposable
    {
        /// <summary>HALCON 返回的模型重投影均方根误差，单位为像素。</summary>
        public readonly double Error;

        /// <summary>每台相机相对于参考相机的 HALCON 位姿，平移单位为米。</summary>
        public readonly HTuple[] Poses;

        /// <summary>联合优化后各相机的 HALCON 内参，顺序与外参相同。固定内参模式时为 null。</summary>
        public readonly HTuple[] OptimizedIntrinsics;

        /// <summary>已转换到参考相机坐标系的托管三维数据，与外参使用同一相机顺序。</summary>
        public readonly CalibrationScene Scene;

        /// <summary>
        /// 接管已校验的位姿、三维数据和可选内参，使导出始终使用同一轮求解的结果。
        /// </summary>
        /// <param name="error">联合标定的重投影均方根误差，单位为像素。</param>
        /// <param name="poses">HALCON 位姿元组，所有权转移给本结果。</param>
        /// <param name="optimizedIntrinsics">联合优化返回的内参元组，与位姿一一对应，所有权转移给本结果。固定内参模式传入 null。</param>
        /// <param name="scene">与外参同一轮求解的三维数据，调用方传入后应保持数据稳定。</param>
        public CalibrationResult(double error, HTuple[] poses, HTuple[] optimizedIntrinsics, CalibrationScene scene)
        {
            Error = error;
            Poses = poses;
            OptimizedIntrinsics = optimizedIntrinsics;
            Scene = scene;
        }

        /// <summary>
        /// 释放结果持有的 HALCON 内参与位姿元组。调用前须结束显示和文件导出。
        /// </summary>
        public void Dispose()
        {
            foreach (HTuple pose in Poses)
                pose.Dispose();
            if (OptimizedIntrinsics != null)
                foreach (HTuple parameters in OptimizedIntrinsics)
                    parameters.Dispose();
        }
    }

    /// <summary>
    /// 保存从文件加载的起始内参和公共标定板描述路径，支持固定内参或优化内外参的联合标定。
    /// 用户 ID 按升序映射到 HALCON 连续索引，索引 0 恒为参考相机。实例持有 HALCON 内参元组，
    /// 调用方应串行调用并在采集、导入和求解结束后释放实例。
    /// </summary>
    internal sealed class CalibrationSession : IDisposable
    {
        /// <summary>按 ID 升序排列的相机配置，首项为参考相机。</summary>
        public readonly IReadOnlyList<CameraInput> Cameras;

        /// <summary>记录 HALCON 描述文件路径，用于每次重建联合标定模型。</summary>
        private readonly string descriptor;

        /// <summary>原始 HALCON 内参元组，按相机索引排列并由会话持有。</summary>
        private readonly HTuple[] intrinsics;

        /// <summary>每台相机标定内参所用图像的尺寸，单位为像素。</summary>
        private readonly (int Width, int Height)[] sizes;

        /// <summary>
        /// 校验相机 ID、序列号、内参格式及标定板描述文件。先按相机 ID 排序，再加载每台相机的内参，
        /// 并试建模型校验描述文件。加载失败时释放已读取的元组，异常包含出错文件或相机 ID。
        /// </summary>
        /// <param name="cameras">至少两台相机的配置，ID 必须为唯一正整数，非空序列号不得重复。</param>
        /// <param name="descriptor">所有相机共用的 HALCON 标定板描述文件完整路径。</param>
        public CalibrationSession(IEnumerable<CameraInput> cameras, string descriptor)
        {
            Cameras = Array.AsReadOnly(cameras.OrderBy(camera => camera.Id).ToArray());
            if (Cameras.Count < 2 || Cameras.Any(camera => camera.Id < 1) ||
                Cameras.Select(camera => camera.Id).Distinct().Count() != Cameras.Count)
                throw new InvalidOperationException("请配置至少两台相机，并为每台相机指定不同的正整数 ID。");

            string[] serials = Cameras.Where(camera => camera.Serial.Length != 0).Select(camera => camera.Serial).ToArray();
            if (serials.Distinct(StringComparer.OrdinalIgnoreCase).Count() != serials.Length)
                throw new InvalidOperationException("同一个相机序列号只能绑定一个 ID。");
            if (!File.Exists(descriptor))
                throw new FileNotFoundException("请选择有效的 HALCON 标定板描述文件。", descriptor);

            this.descriptor = descriptor;
            intrinsics = new HTuple[Cameras.Count];
            sizes = new (int, int)[Cameras.Count];
            try
            {
                for (int i = 0; i < Cameras.Count; i++)
                {
                    CameraInput camera = Cameras[i];
                    if (!File.Exists(camera.IntrinsicPath))
                        throw new FileNotFoundException($"相机 {camera.Id} 的内参文件不存在。", camera.IntrinsicPath);

                    try
                    {
                        HOperatorSet.ReadCamPar(camera.IntrinsicPath, out intrinsics[i]);
                        HTuple parameters = intrinsics[i];
                        string model = parameters[0].S;
                        if (!model.StartsWith("area_scan_", StringComparison.Ordinal) &&
                            !model.StartsWith("telecentric_area_scan_", StringComparison.Ordinal))
                            throw new InvalidOperationException($"相机 {camera.Id} 的内参模型 {model} 不是面阵相机模型。");

                        // HALCON 的面阵模型将图像宽度和高度放在元组末尾，前面的模型参数数量可能不同。
                        sizes[i] = (parameters[parameters.Length - 2].I, parameters[parameters.Length - 1].I);
                    }
                    catch (HOperatorException ex)
                    {
                        throw new InvalidOperationException($"相机 {camera.Id} 内参读取失败：{camera.IntrinsicPath}。{ex.Message}", ex);
                    }
                }

                using (HTuple model = CreateModel())
                    HOperatorSet.ClearCalibData(model);
            }
            catch
            {
                Dispose();
                throw;
            }
        }

        /// <summary>
        /// 校验采集或导入图像的像素尺寸与固定内参一致。几何参数不匹配时拒绝该张图像的观测，
        /// 防止尺寸变化造成主点或焦距失效。
        /// </summary>
        /// <param name="cameraIndex">相机在按 ID 升序排列的配置中的索引，从 0 开始。</param>
        /// <param name="image">待校验的 HALCON 图像，本方法借用图像且不负责释放。</param>
        /// <exception cref="InvalidOperationException">尺寸与该相机的内参不一致。</exception>
        public void ValidateImage(int cameraIndex, HImage image)
        {
            image.GetImageSize(out int width, out int height);
            var expected = sizes[cameraIndex];
            if (width != expected.Width || height != expected.Height)
                throw new InvalidOperationException(
                    $"相机 {Cameras[cameraIndex].Id} 的图像尺寸为 {width}×{height}，内参要求 {expected.Width}×{expected.Height}。");
        }

        /// <summary>
        /// 在临时模型中逐组检查各路已有图像，缺图或单张失败均记录原因，并继续检测组内其余相机。
        /// 该过程用于采图、导入及切换预览，不修改会话内参也不求解外参。
        /// </summary>
        /// <param name="groups">待检测的图像组，编号必须唯一，检测完成前调用方不得释放图像。</param>
        /// <returns>按图像组编号索引的检测结论，含每台相机的标定点或失败原因。</returns>
        public Dictionary<int, GroupInspection> Inspect(IReadOnlyList<ImageGroup> groups)
        {
            var results = new Dictionary<int, GroupInspection>();
            using (HTuple model = CreateModel())
            {
                try
                {
                    for (int poseIndex = 0; poseIndex < groups.Count; poseIndex++)
                    {
                        ImageGroup group = groups[poseIndex];
                        var observations = new Observation[Cameras.Count];
                        var errors = new string[Cameras.Count];
                        for (int i = 0; i < Cameras.Count; i++)
                        {
                            if (group.Images[i] == null)
                            {
                                errors[i] = "本组无图像。";
                                continue;
                            }
                            try
                            {
                                FindBoard(model, i, poseIndex, group.Images[i]);
                                observations[i] = ReadObservation(model, i, poseIndex);
                            }
                            catch (Exception ex) when (ex is HalconException || ex is InvalidOperationException)
                            {
                                errors[i] = ex.Message;
                            }
                        }
                        results.Add(group.Number, new GroupInspection(observations, errors));
                    }
                }
                finally
                {
                    HOperatorSet.ClearCalibData(model);
                }
            }
            return results;
        }

        /// <summary>
        /// 检测待用图像并启动联合标定。每组独立检查各路，至少两路观察到板时才提供共视约束。
        /// 此入口适用于调用方尚未检测过图像的离线批次。
        /// </summary>
        /// <param name="groups">待检测的图像组，编号唯一。每组按当前配置索引排列并允许缺图，调用期间不得释放。</param>
        /// <param name="optimizeIntrinsics">为真时使用输入内参作为初值共同优化内外参，为假时只优化外参与标定板位姿。</param>
        /// <returns>独立于临时模型的标定结果，由调用方负责释放。</returns>
        /// <exception cref="InvalidOperationException">没有合格摆位、共视链断开、求解结果无效或固定内参发生变化。</exception>
        /// <exception cref="HalconException">模型建立、求解或结果读取失败。</exception>
        /// <remarks>须与同一会话的其他操作串行执行，调用期间借用图像。内部释放临时 HALCON 模型。</remarks>
        public CalibrationResult Calibrate(IReadOnlyList<ImageGroup> groups, bool optimizeIntrinsics = false)
        {
            return Calibrate(groups, Inspect(groups), optimizeIntrinsics);
        }

        /// <summary>
        /// 使用已检测的观测选择摆位并预检全部配置相机的共视链。只将所选观测提取到正式 HALCON 模型，
        /// 保留标记轮廓供二阶段优化。固定内参时逐台复核，联调时保留优化后的内参和参与求解的三维观测。
        /// </summary>
        /// <param name="groups">当前会话的图像组，编号唯一、顺序稳定。每组按当前配置索引排列并允许缺图。</param>
        /// <param name="inspections">同一会话生成的逐组检测结果，按组编号索引，须覆盖全部输入组。</param>
        /// <param name="optimizeIntrinsics">为真时联合优化内参、外参及板姿态，为假时固定输入内参。</param>
        /// <returns>标定结果和参与求解的三维观测，由调用方负责释放结果中的 HALCON 元组。</returns>
        /// <exception cref="InvalidOperationException">无合格摆位、共视链断开、已通过观测在正式模型中检测失败或求解结果无效。</exception>
        /// <exception cref="HalconException">正式模型建立、求解或结果读取失败。</exception>
        /// <remarks>在会话的串行后台操作中调用，输入组、图像和检测结果须保持有效且不得改变。返回前释放临时模型。</remarks>
        internal CalibrationResult Calibrate(IReadOnlyList<ImageGroup> groups,
            IReadOnlyDictionary<int, GroupInspection> inspections, bool optimizeIntrinsics)
        {
            if (groups.Count == 0)
                throw new InvalidOperationException("请先采集或导入标定图像组。");

            var accepted = groups.Where(group => inspections[group.Number].IsEligible)
                .Select(group => (Group: group, Cameras: Enumerable.Range(0, Cameras.Count)
                    .Where(index => inspections[group.Number].Observations[index] != null).ToArray()))
                .ToArray();
            if (accepted.Length == 0)
                throw new InvalidOperationException("没有至少两台相机成功检测到标定板的摆位。");
            int[][] observedCameras = accepted.Select(item => item.Cameras).ToArray();
            CheckCoVisibility(observedCameras);

            var poses = new HTuple[Cameras.Count];
            var optimizedIntrinsics = optimizeIntrinsics ? new HTuple[Cameras.Count] : null;
            try
            {
                using (HTuple model = CreateModel(optimizeIntrinsics))
                try
                {
                    for (int poseIndex = 0; poseIndex < accepted.Length; poseIndex++)
                    {
                        var item = accepted[poseIndex];
                        // 姿态索引按入选摆位连续分配，各观测始终保留配置中的相机索引。
                        foreach (int cameraIndex in item.Cameras)
                        {
                            try
                            {
                                FindBoard(model, cameraIndex, poseIndex, item.Group.Images[cameraIndex]);
                            }
                            catch (Exception ex) when (ex is HalconException || ex is InvalidOperationException)
                            {
                                throw new InvalidOperationException(
                                    $"第 {item.Group.Number} 组，相机 {Cameras[cameraIndex].Id} 的正式标定检测失败：{ex.Message}", ex);
                            }
                        }
                    }

                    HOperatorSet.CalibrateCameras(model, out HTuple error);
                    using (error)
                    {
                        if (double.IsNaN(error.D) || double.IsInfinity(error.D))
                            throw new InvalidOperationException("标定未得到有效的重投影误差。");
                        for (int i = 0; i < Cameras.Count; i++)
                        {
                            HOperatorSet.GetCalibData(model, "camera", i, "params", out HTuple actual);
                            if (optimizeIntrinsics)
                            {
                                optimizedIntrinsics[i] = actual;
                            }
                            else
                            {
                                using (actual)
                                using (HTuple unchanged = actual.TupleEqual(intrinsics[i]))
                                {
                                    if (unchanged.I == 0)
                                        throw new InvalidOperationException($"相机 {Cameras[i].Id} 的求解后内参与输入不一致。");
                                }
                            }
                            HOperatorSet.GetCalibData(model, "camera", i, "pose", out poses[i]);
                        }
                        return new CalibrationResult(error.D, poses, optimizedIntrinsics,
                            CalibrationScene.Read(model, poses, accepted.Select(item => item.Group.Number).ToArray(),
                                observedCameras, optimizedIntrinsics));
                    }
                }
                finally
                {
                    HOperatorSet.ClearCalibData(model);
                }
            }
            catch
            {
                foreach (HTuple pose in poses)
                    pose?.Dispose();
                if (optimizedIntrinsics != null)
                    foreach (HTuple parameters in optimizedIntrinsics)
                        parameters?.Dispose();
                throw;
            }
        }

        /// <summary>
        /// 在几何求解前检查所有配置相机是否能由同摆位的观测串联到参考相机。
        /// 每组的首个观察相机与组内其他相机建立双向连接，以更少的边保留该组的连通关系。
        /// </summary>
        /// <param name="observedCameras">每个入选摆位的成功相机索引数组。每组至少两个互异且有效的配置索引。</param>
        /// <exception cref="InvalidOperationException">存在无法通过共视链到达参考相机的配置相机，异常列出其相机 ID。</exception>
        private void CheckCoVisibility(IReadOnlyList<int[]> observedCameras)
        {
            var neighbors = Cameras.Select(camera => new List<int>()).ToArray();
            foreach (int[] cameras in observedCameras)
            {
                for (int i = 1; i < cameras.Length; i++)
                {
                    neighbors[cameras[0]].Add(cameras[i]);
                    neighbors[cameras[i]].Add(cameras[0]);
                }
            }

            var reachable = new bool[Cameras.Count];
            var pending = new Queue<int>();
            reachable[0] = true;
            pending.Enqueue(0);
            while (pending.Count != 0)
            {
                foreach (int adjacent in neighbors[pending.Dequeue()])
                {
                    if (reachable[adjacent])
                        continue;
                    reachable[adjacent] = true;
                    pending.Enqueue(adjacent);
                }
            }

            int[] disconnected = Cameras.Where((camera, index) => !reachable[index]).Select(camera => camera.Id).ToArray();
            if (disconnected.Length != 0)
                throw new InvalidOperationException(
                    $"共视链断开，无法连接到参考相机 {Cameras[0].Id} 的相机 ID：{string.Join("、", disconnected)}。请补采能连接这些相机的共视摆位。");
        }

        /// <summary>
        /// 校验图像像素尺寸，必要时将 RGB 图像转为灰度，并提取并记录该图的标定点与板位姿。
        /// 临时灰度图在检测后释放，原图仍供预览和保存。
        /// </summary>
        /// <param name="model">已配置起始内参及标定板的 HALCON 模型句柄。</param>
        /// <param name="cameraIndex">图像所属相机的连续索引。</param>
        /// <param name="poseIndex">同一时刻采集的所有图像共用的标定板姿态索引。</param>
        /// <param name="image">借用的原始图像，支持单通道和 RGB 图像。</param>
        private void FindBoard(HTuple model, int cameraIndex, int poseIndex, HImage image)
        {
            ValidateImage(cameraIndex, image);
            using (var empty = new HTuple())
            using (HImage gray = image.CountChannels() == 3 ? image.Rgb1ToGray() : null)
                HOperatorSet.FindCalibObject(gray ?? image, model, cameraIndex, 0, poseIndex, empty, empty);
        }

        /// <summary>
        /// 创建新的 HALCON 标定模型，显式选择索引 0 为参考相机，
        /// 为每台相机保留输入文件的模型类型、写入初值，并绑定同一个标定板。
        /// </summary>
        /// <param name="optimizeIntrinsics">默认固定所有内参。开启后固定纵向像元尺寸 Sy，为焦距与像元尺寸提供尺度基准。</param>
        /// <returns>模型句柄。调用方须先清除模型，再释放句柄元组。</returns>
        /// <exception cref="HalconException">HALCON 无法建立模型、设置内参或读取描述文件。</exception>
        private HTuple CreateModel(bool optimizeIntrinsics = false)
        {
            HOperatorSet.CreateCalibData("calibration_object", Cameras.Count, 1, out HTuple model);
            try
            {
                using (var empty = new HTuple())
                {
                    for (int i = 0; i < Cameras.Count; i++)
                    {
                        HOperatorSet.SetCalibDataCamParam(model, i, empty, intrinsics[i]);
                        HOperatorSet.SetCalibData(model, "camera", i, "excluded_settings", optimizeIntrinsics ? "sy" : "params");
                    }
                }
                // HALCON 只允许把已经设置内参的相机选为参考相机。
                HOperatorSet.SetCalibData(model, "model", "general", "reference_camera", 0);
                HOperatorSet.SetCalibDataCalibObject(model, 0, descriptor);
                return model;
            }
            catch
            {
                using (model)
                    HOperatorSet.ClearCalibData(model);
                throw;
            }
        }

        /// <summary>
        /// 读取当前图像的标定点，并把标定板上的原点与两条长 20 毫米的坐标轴端点变换到相机坐标，
        /// 再用固定内参把它们投影回图像。预览点不参与额外的拟合。
        /// </summary>
        /// <param name="model">含有该图观测记录的 HALCON 模型句柄，本方法不取得所有权。</param>
        /// <param name="cameraIndex">记录对应的 HALCON 相机索引。</param>
        /// <param name="poseIndex">同组图像共用的 HALCON 标定板姿态索引。</param>
        /// <returns>已复制到托管内存的标定点和坐标轴，用于预览。</returns>
        private Observation ReadObservation(HTuple model, int cameraIndex, int poseIndex)
        {
            const double axisLength = 0.02;
            HOperatorSet.GetCalibDataObservPoints(model, cameraIndex, 0, poseIndex,
                out HTuple rows, out HTuple columns, out HTuple indices, out HTuple boardInCamera);
            using (rows)
            using (columns)
            using (indices)
            using (boardInCamera)
            using (var boardX = new HTuple(new[] { 0.0, axisLength, 0.0 }))
            using (var boardY = new HTuple(new[] { 0.0, 0.0, axisLength }))
            using (var boardZ = new HTuple(new[] { 0.0, 0.0, 0.0 }))
            {
                HOperatorSet.PoseToHomMat3d(boardInCamera, out HTuple matrix);
                using (matrix)
                {
                    HOperatorSet.AffineTransPoint3d(matrix, boardX, boardY, boardZ, out HTuple x, out HTuple y, out HTuple z);
                    using (x)
                    using (y)
                    using (z)
                    {
                        HOperatorSet.Project3dPoint(x, y, z, intrinsics[cameraIndex], out HTuple axisRows, out HTuple axisColumns);
                        using (axisRows)
                        using (axisColumns)
                            return new Observation(rows.DArr, columns.DArr, axisRows.DArr, axisColumns.DArr);
                    }
                }
            }
        }

        /// <summary>
        /// 借用二维会话从输入文件加载的固定内参，供微调在固定内参模式下复用精确的会话参数。
        /// </summary>
        /// <param name="cameraIndex">按相机 ID 升序排列的会话索引，从零开始。</param>
        /// <returns>会话持有的 HALCON 内参元组。调用方不得修改或释放，在会话释放之后不得访问。</returns>
        internal HTuple BorrowIntrinsics(int cameraIndex) => intrinsics[cameraIndex];

        /// <summary>
        /// 释放从文件加载的全部 HALCON 内参。调用前须结束使用本会话的后台任务。
        /// </summary>
        public void Dispose()
        {
            foreach (HTuple parameters in intrinsics)
                parameters?.Dispose();
        }
    }
}
