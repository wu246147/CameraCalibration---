using System;
using System.Collections.Generic;
using System.Linq;
using System.Windows.Media.Media3D;

namespace MultiCameraCalibration.LaserRefinement
{
    /// <summary>
    /// 一个摆位对单路外参的约束。板面来自参考相机，激光点保留在观测相机坐标中。
    /// 所有位置均为米，法向为单位向量。构造后数组只读，拟合和评价共享同一批有效点。
    /// </summary>
    internal sealed class PlaneSample
    {
        /// <summary>参考系内的板面原点和板坐标正 Z 对应的单位法向。</summary>
        internal readonly Point3D Origin;
        internal readonly Vector3D Normal;

        /// <summary>通过板内筛选的本机三维点，单位为米。</summary>
        internal readonly Point3D[] Points;

        /// <summary>保存由独立观测建立的板面及本机激光点，供拟合或留出评价使用。</summary>
        /// <param name="boardToReference">参考相机观测得到的板到参考相机刚体变换，平移为米。</param>
        /// <param name="points">非空有效激光点数组，构造后须保持内容不变。</param>
        internal PlaneSample(Matrix3D boardToReference, Point3D[] points)
        {
            Origin = boardToReference.Transform(new Point3D());
            Normal = boardToReference.Transform(new Vector3D(0, 0, 1));
            Normal.Normalize();
            Points = points;
        }

        /// <summary>计算参考相机坐标点沿板正法向的有符号距离。</summary>
        /// <param name="point">已经变换到参考相机坐标系的点，单位为米。</param>
        /// <returns>有符号点到板面距离，单位为米。</returns>
        internal double Distance(Point3D point) => Vector3D.DotProduct(Normal, point - Origin);
    }

    /// <summary>
    /// 对一台相机执行六自由度点到板面拟合。仅使用拟合摆位，输入矩阵和样本均不被修改。
    /// 每组拥有相同权重，组内采用 Huber 损失，最后复核加权约束，避免由离群点支撑可观测性。
    /// </summary>
    internal static class RefinementSolver
    {
        /// <summary>Huber 损失从二次切换到线性的距离，单位为米。</summary>
        internal const double HuberDistance = 0.0005;

        /// <summary>六个增量对应参考系内的平移及以样本半径缩放的轴角分量。</summary>
        private const int Dof = 6;

        /// <summary>
        /// 从原始本机到参考变换出发做阻尼迭代。以点云中心为旋转支点，按点云半径缩放旋转雅可比，
        /// 使平移和转动的可观测性可比较。每步复合轴角刚体增量并且只接受目标降低的步骤。
        /// </summary>
        /// <param name="initial">已验收的本机到参考相机变换，平移为米，旋转为正交矩阵。</param>
        /// <param name="samples">至少四个独立拟合摆位，每组必须含已固定的有效激光点。</param>
        /// <returns>同方向的候选刚体变换，平移为米。</returns>
        /// <exception cref="InvalidOperationException">板法向或六自由度退化、点云尺度过小或迭代未收敛。</exception>
        internal static Matrix3D Fit(Matrix3D initial, IReadOnlyList<PlaneSample> samples)
        {
            if (samples.Count < 4 || samples.Any(sample => sample.Points.Length < 20))
                throw new InvalidOperationException("至少需要四个拟合摆位，每组每路至少有 20 个有效激光点。");

            var normals = new double[3, 3];
            var centerSum = new Vector3D();
            foreach (PlaneSample sample in samples)
            {
                var normal = new[] { sample.Normal.X, sample.Normal.Y, sample.Normal.Z };
                for (int i = 0; i < 3; i++)
                    for (int j = 0; j < 3; j++)
                        normals[i, j] += normal[i] * normal[j] / samples.Count;
                foreach (Point3D point in sample.Points)
                    centerSum += (Vector3D)initial.Transform(point) / (samples.Count * (double)sample.Points.Length);
            }
            CheckSpectrum(normals, 0.0025, "拟合板面法向覆盖不足，请增加绕不同轴倾斜的摆位。");
            var center = (Point3D)centerSum;
            double radius = Math.Sqrt(samples.Average(sample =>
                sample.Points.Average(point => (initial.Transform(point) - center).LengthSquared)));
            if (radius < 0.001 || double.IsNaN(radius) || double.IsInfinity(radius))
                throw new InvalidOperationException("拟合激光点的空间跨度不足。");

            Matrix3D current = initial;
            double damping = 1e-5;
            for (int iteration = 0; iteration < 80; iteration++)
            {
                var system = new double[Dof, Dof];
                var gradient = new double[Dof];
                double cost = Accumulate(current, samples, center, radius, system, gradient);
                CheckSpectrum(system, 1e-5, "激光点到板面约束无法稳定辨识六自由度。请增加倾角和点位分布。");
                if (gradient.Max(value => Math.Abs(value)) < 1e-11)
                    return current;

                for (int i = 0; i < Dof; i++)
                    system[i, i] += damping;
                double[] step = Solve(system, gradient);
                var axis = new Vector3D(step[3], step[4], step[5]) / radius;
                double angle = axis.Length;
                Matrix3D trial = current;
                trial.Translate(-centerSum);
                if (angle > 0)
                    trial.Rotate(new Quaternion(axis / angle, angle * 180 / Math.PI));
                trial.Translate(centerSum + new Vector3D(step[0], step[1], step[2]));

                if (Accumulate(trial, samples, center, radius, null, null) < cost)
                {
                    current = trial;
                    damping = Math.Max(1e-10, damping / 3);
                }
                else
                {
                    damping *= 10;
                    if (damping > 1e5)
                        break;
                }
            }
            throw new InvalidOperationException("激光外参拟合未收敛。请检查板面观测、初始外参和激光点质量。");
        }

        /// <summary>
        /// 累加等摆位权重的 Huber 目标，并可同时建立加权正规方程。
        /// 微小轴角对距离的导数为 (点减支点) 与法向的叉积，再除以点云半径。
        /// </summary>
        /// <param name="matrix">本机到参考相机变换，平移为米。</param>
        /// <param name="samples">非空拟合样本，单位法向和点数已检查。</param>
        /// <param name="center">参考相机坐标中的旋转支点，单位为米。</param>
        /// <param name="radius">为正的点云半径，单位为米。</param>
        /// <param name="system">可为空。传入时累加 6×6 加权正规矩阵。</param>
        /// <param name="gradient">与正规矩阵同时传入的 6 项梯度累加数组，否则为空。</param>
        /// <returns>以米平方计的平均稳健损失。</returns>
        private static double Accumulate(Matrix3D matrix, IReadOnlyList<PlaneSample> samples,
            Point3D center, double radius, double[,] system, double[] gradient)
        {
            double cost = 0;
            var jacobian = new double[Dof];
            foreach (PlaneSample sample in samples)
            {
                double groupWeight = 1.0 / (samples.Count * (double)sample.Points.Length);
                Vector3D normal = sample.Normal;
                jacobian[0] = normal.X;
                jacobian[1] = normal.Y;
                jacobian[2] = normal.Z;
                foreach (Point3D local in sample.Points)
                {
                    Point3D point = matrix.Transform(local);
                    double residual = sample.Distance(point);
                    double absolute = Math.Abs(residual);
                    cost += groupWeight * (absolute <= HuberDistance
                        ? 0.5 * residual * residual : HuberDistance * (absolute - 0.5 * HuberDistance));
                    if (system == null)
                        continue;
                    double weight = groupWeight * (absolute <= HuberDistance ? 1 : HuberDistance / absolute);
                    Vector3D rotation = Vector3D.CrossProduct((point - center) / radius, normal);
                    jacobian[3] = rotation.X;
                    jacobian[4] = rotation.Y;
                    jacobian[5] = rotation.Z;
                    for (int i = 0; i < Dof; i++)
                    {
                        gradient[i] += weight * jacobian[i] * residual;
                        for (int j = 0; j < Dof; j++)
                            system[i, j] += weight * jacobian[i] * jacobian[j];
                    }
                }
            }
            return cost;
        }

        /// <summary>
        /// 用 Jacobi 平面旋转求小型对称矩阵的特征谱。每次消除最大非对角项，
        /// 用最小特征值与最大特征值的比值判断弱约束。
        /// </summary>
        /// <param name="values">3×3 法向矩阵或 6×6 正规矩阵，检查时保持原值。</param>
        /// <param name="minimumRatio">允许的最小特征值与最大特征值之比，须大于零。</param>
        /// <param name="error">约束退化时抛出的中文诊断。</param>
        /// <exception cref="InvalidOperationException">矩阵退化或特征谱无法求得。</exception>
        private static void CheckSpectrum(double[,] values, double minimumRatio, string error)
        {
            var matrix = (double[,])values.Clone();
            int size = matrix.GetLength(0);
            for (int iteration = 0; iteration < 100; iteration++)
            {
                int p = 0, q = 1;
                for (int i = 0; i < size; i++)
                    for (int j = i + 1; j < size; j++)
                        if (Math.Abs(matrix[i, j]) > Math.Abs(matrix[p, q]))
                        {
                            p = i;
                            q = j;
                        }
                double off = matrix[p, q];
                if (Math.Abs(off) < 1e-14)
                {
                    double[] diagonal = Enumerable.Range(0, size).Select(i => matrix[i, i]).ToArray();
                    if (!(diagonal.Min() > minimumRatio * diagonal.Max()))
                        throw new InvalidOperationException(error);
                    return;
                }
                double angle = 0.5 * Math.Atan2(2 * off, matrix[q, q] - matrix[p, p]);
                double c = Math.Cos(angle), s = Math.Sin(angle);
                double a = matrix[p, p], b = matrix[q, q];
                matrix[p, p] = c * c * a - 2 * c * s * off + s * s * b;
                matrix[q, q] = s * s * a + 2 * c * s * off + c * c * b;
                matrix[p, q] = matrix[q, p] = 0;
                for (int k = 0; k < size; k++)
                {
                    if (k == p || k == q)
                        continue;
                    double x = matrix[k, p], y = matrix[k, q];
                    matrix[k, p] = matrix[p, k] = c * x - s * y;
                    matrix[k, q] = matrix[q, k] = s * x + c * y;
                }
            }
            throw new InvalidOperationException(error);
        }

        /// <summary>用带部分主元的消元求解阻尼正规方程，右端取梯度的负值。</summary>
        /// <param name="matrix">已通过可观测性检查并加入正阻尼的 6×6 矩阵，原地覆盖。</param>
        /// <param name="gradient">六个梯度分量，保持原值。</param>
        /// <returns>六个刚体增量，后三项为按半径缩放后的轴角分量。</returns>
        private static double[] Solve(double[,] matrix, double[] gradient)
        {
            double[] step = gradient.Select(value => -value).ToArray();
            for (int i = 0; i < Dof; i++)
            {
                int pivot = i;
                for (int j = i + 1; j < Dof; j++)
                    if (Math.Abs(matrix[j, i]) > Math.Abs(matrix[pivot, i]))
                        pivot = j;
                for (int k = i; k < Dof; k++)
                    (matrix[i, k], matrix[pivot, k]) = (matrix[pivot, k], matrix[i, k]);
                (step[i], step[pivot]) = (step[pivot], step[i]);
                for (int j = i + 1; j < Dof; j++)
                {
                    double factor = matrix[j, i] / matrix[i, i];
                    for (int k = i + 1; k < Dof; k++)
                        matrix[j, k] -= factor * matrix[i, k];
                    step[j] -= factor * step[i];
                }
            }
            for (int i = Dof - 1; i >= 0; i--)
            {
                for (int j = i + 1; j < Dof; j++)
                    step[i] -= matrix[i, j] * step[j];
                step[i] /= matrix[i, i];
            }
            return step;
        }
    }
}
