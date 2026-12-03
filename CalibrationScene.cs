using System;
using System.Collections.Generic;
using System.Windows.Media.Media3D;
using HalconDotNet;

namespace MultiCameraCalibration
{
    /// <summary>
    /// 保存一次联合标定的三维预览快照。相机变换和标定板观测变换均以最小 ID 的相机为参考，
    /// 平移单位为毫米。板上的标记点保留在标定板自身坐标系中，供界面按每次观测的位姿复用。
    /// 数据由标定后台线程写入，交付后只读，无需持有或释放 HALCON 句柄。
    /// </summary>
    internal sealed class CalibrationScene
    {
        private const double MillimetersPerMeter = 1000;

        /// <summary>按相机 ID 升序排列的相机到参考相机的变换。首项为参考相机自身的变换。</summary>
        public readonly Matrix3D[] CameraTransforms;

        /// <summary>标定板到参考相机的观测变换。第一维为相机索引，第二维对应图像组编号数组。</summary>
        public readonly Matrix3D[,] BoardTransforms;

        /// <summary>实际入选求解的原始图像组编号，保持标定模型的姿态索引顺序。</summary>
        public readonly int[] GroupNumbers;

        /// <summary>标定板描述中的标记中心，使用板局部坐标系，单位为毫米。</summary>
        public readonly Point3D[] BoardMarks;

        /// <summary>
        /// 接管已转换的三维数据，使标定模型清除后仍可按相机和原图组索引查看观测。
        /// </summary>
        /// <param name="cameraTransforms">每台相机到参考相机的变换，按相机 ID 升序排列。</param>
        /// <param name="boardTransforms">二维板姿态数组，索引依次为相机和图像组，平移单位为毫米。</param>
        /// <param name="groupNumbers">与第二维一一对应的原始图像组正整数编号。</param>
        /// <param name="boardMarks">非空的板局部标记点坐标，单位为毫米。</param>
        private CalibrationScene(Matrix3D[] cameraTransforms, Matrix3D[,] boardTransforms, int[] groupNumbers, Point3D[] boardMarks)
        {
            CameraTransforms = cameraTransforms;
            BoardTransforms = boardTransforms;
            GroupNumbers = groupNumbers;
            BoardMarks = boardMarks;
        }

        /// <summary>
        /// 在清除正式标定模型前提取三维数据。每次板姿态来自对应相机的独立观测，
        /// 联调时先用本轮内参各自重估板姿，再经外参变换到参考相机，以便在同一场景对照。
        /// </summary>
        /// <param name="model">已成功完成联合标定的有效模型，须在读取期间保持有效。</param>
        /// <param name="cameraPoses">各相机到参考相机的 HALCON 位姿，平移单位为米，与模型相机索引一致。</param>
        /// <param name="groups">按模型姿态索引排序的已采用图像组，仅用于读取组编号。</param>
        /// <param name="optimizedIntrinsics">本轮优化内参，按模型相机索引排列。固定内参模式传入 null 以复用检测时的板姿。</param>
        /// <returns>由调用方持有的纯托管预览数据，平移和标记坐标均已转换为毫米。</returns>
        /// <exception cref="HalconException">标记点、逐图观测或位姿矩阵读取失败，或用优化内参无法估计板姿。</exception>
        /// <exception cref="InvalidOperationException">模型未提供完整的标定板标记坐标。</exception>
        /// <remarks>调用方保留模型及内外参的所有权。本方法释放读取过程中产生的临时元组。</remarks>
        public static CalibrationScene Read(HTuple model, HTuple[] cameraPoses, IReadOnlyList<ImageGroup> groups,
            HTuple[] optimizedIntrinsics)
        {
            var cameraTransforms = new Matrix3D[cameraPoses.Length];
            var boardTransforms = new Matrix3D[cameraPoses.Length, groups.Count];
            var groupNumbers = new int[groups.Count];
            Point3D[] marks = ReadBoardMarks(model);
            for (int group = 0; group < groups.Count; group++)
                groupNumbers[group] = groups[group].Number;

            for (int camera = 0; camera < cameraPoses.Length; camera++)
            {
                Matrix3D cameraInReference = ToMillimeterTransform(cameraPoses[camera]);
                cameraTransforms[camera] = cameraInReference;
                for (int group = 0; group < groups.Count; group++)
                {
                    HTuple boardInCamera;
                    if (optimizedIntrinsics == null)
                        HOperatorSet.GetCalibDataObservPose(model, camera, 0, group, out boardInCamera);
                    else
                        boardInCamera = EstimateBoardPose(model, camera, group, marks, optimizedIntrinsics[camera]);
                    using (boardInCamera)
                    {
                        // WPF 使用行向量，先将板坐标变换到观测相机，再变换到参考相机。
                        boardTransforms[camera, group] = ToMillimeterTransform(boardInCamera) * cameraInReference;
                    }
                }
            }
            return new CalibrationScene(cameraTransforms, boardTransforms, groupNumbers, marks);
        }

        /// <summary>
        /// 使用本轮优化内参和一张图的标记观测重新估计板到相机的位姿，避免在联调场景中继续使用初值对应的板姿。
        /// 按点序号取板坐标，并根据镜头物方投影类型选择透视或远心位姿求解。
        /// </summary>
        /// <param name="model">含有该图标记观测的有效 HALCON 模型，调用方持有。</param>
        /// <param name="camera">观测相机在标定模型中的索引，从 0 开始。</param>
        /// <param name="group">图像组在标定模型中的板姿索引，从 0 开始。</param>
        /// <param name="marks">按 HALCON 标记索引排列的板坐标，单位为毫米。</param>
        /// <param name="parameters">该相机本轮优化的 HALCON 内参，求解期间须保持有效。</param>
        /// <returns>以米为平移单位的 HALCON 板到相机位姿，调用方负责释放。</returns>
        /// <exception cref="HalconException">无法读取观测或估计位姿。</exception>
        private static HTuple EstimateBoardPose(HTuple model, int camera, int group, Point3D[] marks, HTuple parameters)
        {
            HOperatorSet.GetCalibDataObservPoints(model, camera, 0, group,
                out HTuple rows, out HTuple columns, out HTuple indices, out HTuple initialPose);
            using (rows)
            using (columns)
            using (indices)
            using (initialPose)
            {
                var boardX = new double[indices.Length];
                var boardY = new double[indices.Length];
                var boardZ = new double[indices.Length];
                for (int i = 0; i < indices.Length; i++)
                {
                    // x64 HALCON 可返回 64 位索引元组，逐项读取板点序号可兼容两种整数表示。
                    Point3D mark = marks[indices[i].I];
                    boardX[i] = mark.X / MillimetersPerMeter;
                    boardY[i] = mark.Y / MillimetersPerMeter;
                    boardZ[i] = mark.Z / MillimetersPerMeter;
                }
                using (var x = new HTuple(boardX))
                using (var y = new HTuple(boardY))
                using (var z = new HTuple(boardZ))
                {
                    string type = parameters[0].S;
                    bool telecentric = type.StartsWith("area_scan_telecentric", StringComparison.Ordinal) ||
                        type.StartsWith("telecentric_area_scan", StringComparison.Ordinal) ||
                        type.Contains("_object_side_telecentric_") || type.Contains("_bilateral_telecentric_");
                    HOperatorSet.VectorToPose(x, y, z, rows, columns, parameters,
                        telecentric ? "telecentric" : "iterative", "error", out HTuple pose, out HTuple quality);
                    using (quality)
                        return pose;
                }
            }
        }

        /// <summary>
        /// 从模型读取同一块标定板的各个标记中心。通过三轴坐标复用描述文件中的真实标记布局和尺度。
        /// </summary>
        /// <param name="model">已设置索引 0 号标定板的有效 HALCON 模型，调用方负责释放。</param>
        /// <returns>至少一个标记中心，各元素使用标定板坐标系和毫米单位。</returns>
        /// <exception cref="HalconException">读取标记坐标的算子失败。</exception>
        /// <exception cref="InvalidOperationException">没有标记或三轴坐标数量不一致。</exception>
        private static Point3D[] ReadBoardMarks(HTuple model)
        {
            HOperatorSet.GetCalibData(model, "calib_obj", 0, "x", out HTuple x);
            using (x)
            {
                HOperatorSet.GetCalibData(model, "calib_obj", 0, "y", out HTuple y);
                using (y)
                {
                    HOperatorSet.GetCalibData(model, "calib_obj", 0, "z", out HTuple z);
                    using (z)
                    {
                        if (x.Length == 0 || x.Length != y.Length || x.Length != z.Length)
                            throw new InvalidOperationException("标定模型中的标定板标记坐标不完整。");

                        var marks = new Point3D[x.Length];
                        for (int i = 0; i < marks.Length; i++)
                        {
                            marks[i] = new Point3D(x[i].D * MillimetersPerMeter,
                                y[i].D * MillimetersPerMeter, z[i].D * MillimetersPerMeter);
                        }
                        return marks;
                    }
                }
            }
        }

        /// <summary>
        /// 将 HALCON 位姿转换为可在 WPF 中直接作用于三维点的刚体变换。
        /// 由 HALCON 解释位姿的旋转类型，转换时只缩放平移并交换矩阵的列向量和行向量表示。
        /// </summary>
        /// <param name="pose">七元素 HALCON 位姿元组，平移单位为米，读取期间由调用方持有。</param>
        /// <returns>旋转无量纲、平移为毫米的 WPF 仿射矩阵。</returns>
        /// <exception cref="HalconException">HALCON 无法将输入位姿转换为齐次矩阵。</exception>
        private static Matrix3D ToMillimeterTransform(HTuple pose)
        {
            HOperatorSet.PoseToHomMat3d(pose, out HTuple matrix);
            using (matrix)
            {
                // HALCON 以行顺序存放 3×4 矩阵，并将平移放在每行末尾。WPF 将平移放在第四行。
                double[] m = matrix.DArr;
                return new Matrix3D(m[0], m[4], m[8], 0,
                    m[1], m[5], m[9], 0, m[2], m[6], m[10], 0,
                    m[3] * MillimetersPerMeter, m[7] * MillimetersPerMeter, m[11] * MillimetersPerMeter, 1);
            }
        }
    }
}
