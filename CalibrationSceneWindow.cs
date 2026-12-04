using System;
using System.Collections.Generic;
using System.Linq;
using System.Windows;
using System.Windows.Controls;
using System.Windows.Media;
using System.Windows.Media.Media3D;
using HelixToolkit.Wpf;

namespace MultiCameraCalibration
{
    /// <summary>
    /// 以参考相机的坐标系显示全部相机及逐图标定板观测。相机及其板标记使用同一种颜色，
    /// 相机复选框和图像组下拉框控制场景内容。窗口由主窗体在 UI 线程创建并以模态方式打开，
    /// 读取本轮结果的托管快照，关闭窗口无需释放 HALCON 资源。
    /// </summary>
    internal sealed class CalibrationSceneWindow : Window
    {
        /// <summary>由窗口 UI 线程更新的 Helix 视口。</summary>
        private readonly HelixViewport3D view;

        /// <summary>索引 0 显示全部观测，后续索引按快照中的图像组排列。</summary>
        private readonly ComboBox groupSelector;

        /// <summary>与相机顺序一致的可见性开关，同时控制对应相机和该相机的观测。</summary>
        private readonly CheckBox[] cameraSelectors;

        /// <summary>与相机开关逐项对应的原点坐标文本，按筛选状态更新。</summary>
        private readonly TextBlock[] cameraCoordinates;

        /// <summary>与相机索引一一对应的视图和图例用色。</summary>
        private readonly Color[] cameraColors;

        /// <summary>与场景相机索引同序的配置，窗口借用其中的相机 ID。</summary>
        private readonly IReadOnlyList<CameraInput> cameras;

        /// <summary>正式标定完成后产生的三维快照，整个窗口生命周期内只读。</summary>
        private readonly CalibrationScene scene;

        /// <summary>板局部标记区域的线段端点，两个端点为一组，单位为毫米。</summary>
        private readonly Point3D[] boardEdges;

        /// <summary>控制相机示意线框和板坐标轴的绘制尺寸，单位为毫米。</summary>
        private readonly double symbolSize;

        /// <summary>当前可见相机和板观测在参考坐标系中的几何范围，用于适应视野。</summary>
        private Rect3D visibleBounds = Rect3D.Empty;

        /// <summary>
        /// 初始化可旋转、平移和缩放的 Helix 视图。首次显示时装入全部相机和所有已参与标定的图像组，
        /// 并自动适配视野。此构造函数仅在主窗体的 STA 线程调用。
        /// </summary>
        /// <param name="cameras">本轮相机配置，按 ID 升序排列，与结果快照的相机索引一致。</param>
        /// <param name="result">已完成的联合标定结果，借用其中的托管三维快照并显示重投影误差。</param>
        public CalibrationSceneWindow(IReadOnlyList<CameraInput> cameras, CalibrationResult result)
        {
            this.cameras = cameras;
            scene = result.Scene;
            cameraSelectors = new CheckBox[cameras.Count];
            cameraCoordinates = new TextBlock[cameras.Count];
            cameraColors = Enumerable.Range(0, cameras.Count).Select(GetCameraColor).ToArray();

            double minX = scene.BoardMarks.Min(point => point.X);
            double maxX = scene.BoardMarks.Max(point => point.X);
            double minY = scene.BoardMarks.Min(point => point.Y);
            double maxY = scene.BoardMarks.Max(point => point.Y);
            double markZ = scene.BoardMarks[0].Z;
            double markSpan = Math.Max(maxX - minX, maxY - minY);
            double padding = markSpan * 0.06;
            // 线框包围标记区域，标记本身使用描述文件中的实际三维坐标。
            var topLeft = new Point3D(minX - padding, minY - padding, markZ);
            var topRight = new Point3D(maxX + padding, minY - padding, markZ);
            var bottomRight = new Point3D(maxX + padding, maxY + padding, markZ);
            var bottomLeft = new Point3D(minX - padding, maxY + padding, markZ);
            boardEdges = new[] { topLeft, topRight, topRight, bottomRight, bottomRight, bottomLeft, bottomLeft, topLeft };
            symbolSize = Math.Max(1, markSpan);

            Title = "多相机标定 · 3D 结果";
            WindowStartupLocation = WindowStartupLocation.CenterOwner;
            Width = 1140;
            Height = 720;
            MinWidth = 780;
            MinHeight = 490;
            UseLayoutRounding = true;
            Background = Brushes.White;
            FontSize = 13;

            var layout = new DockPanel { Background = Brushes.White };
            Content = layout;
            var summary = new TextBlock
            {
                Text = $"参考相机 {cameras[0].Id}   ·   {cameras.Count} 台相机   ·   {scene.GroupNumbers.Length} 组图像   ·   RMS {result.Error:F4} px   ·   长度单位 mm",
                Margin = new Thickness(16, 13, 16, 13),
                TextWrapping = TextWrapping.Wrap
            };
            DockPanel.SetDock(summary, Dock.Top);
            layout.Children.Add(summary);

            var filterPanel = new StackPanel { Margin = new Thickness(14) };
            var sidebar = new ScrollViewer
            {
                Width = 232,
                Background = new SolidColorBrush(Color.FromRgb(241, 245, 249)),
                VerticalScrollBarVisibility = ScrollBarVisibility.Auto,
                Content = filterPanel
            };
            DockPanel.SetDock(sidebar, Dock.Right);
            layout.Children.Add(sidebar);

            groupSelector = new ComboBox { Margin = new Thickness(0, 6, 0, 15), MinHeight = 27 };
            groupSelector.Items.Add("全部图像组");
            foreach (int number in scene.GroupNumbers)
                groupSelector.Items.Add($"第 {number} 组");
            groupSelector.SelectedIndex = 0;
            filterPanel.Children.Add(new TextBlock { Text = "图像组", FontWeight = FontWeights.SemiBold });
            filterPanel.Children.Add(groupSelector);
            var fit = new Button { Content = "适应视野", MinHeight = 28 };
            fit.Click += (sender, args) => FitView();
            filterPanel.Children.Add(fit);
            filterPanel.Children.Add(new TextBlock
            {
                Text = "板坐标轴：红 X、绿 Y、蓝 Z",
                Margin = new Thickness(0, 14, 0, 16)
            });
            filterPanel.Children.Add(new TextBlock { Text = "相机及其观测", FontWeight = FontWeights.SemiBold });

            for (int i = 0; i < cameras.Count; i++)
            {
                var label = new StackPanel { Orientation = Orientation.Horizontal };
                label.Children.Add(new Border
                {
                    Width = 12, Height = 12, Margin = new Thickness(2, 0, 6, 0),
                    Background = new SolidColorBrush(cameraColors[i])
                });
                label.Children.Add(new TextBlock { Text = $"相机 {cameras[i].Id}" + (i == 0 ? "（参考）" : "") });
                var selector = new CheckBox { Content = label, IsChecked = true, Margin = new Thickness(0, 8, 0, 2) };
                var coordinates = new TextBlock
                {
                    Foreground = Brushes.DimGray, Margin = new Thickness(25, 0, 0, 5),
                    FontSize = 12, TextWrapping = TextWrapping.Wrap
                };
                cameraSelectors[i] = selector;
                cameraCoordinates[i] = coordinates;
                filterPanel.Children.Add(selector);
                filterPanel.Children.Add(coordinates);
                selector.Checked += (sender, args) => RefreshScene();
                selector.Unchecked += (sender, args) => RefreshScene();
            }

            view = new HelixViewport3D
            {
                Background = new SolidColorBrush(Color.FromRgb(16, 26, 37)),
                ShowCoordinateSystem = true,
                ShowViewCube = true,
                ModelUpDirection = new Vector3D(0, -1, 0),
                Camera = new PerspectiveCamera(new Point3D(4, -3, -6), new Vector3D(-4, 3, 6),
                    new Vector3D(0, -1, 0), 45)
            };
            layout.Children.Add(view);
            groupSelector.SelectionChanged += (sender, args) => RefreshScene();
            Loaded += (sender, args) => FitView();
            RefreshScene();
        }

        /// <summary>
        /// 按当前筛选重建场景并更新右侧原点坐标，保留当前观察方向和缩放。缺少观测的相机只显示自身位置。
        /// 按相机合并已有观测的板边框、标记和
        /// 同轴线段，避免每个标记单独创建三维对象。仅在本窗口的 UI 线程执行。
        /// </summary>
        private void RefreshScene()
        {
            view.Children.Clear();
            visibleBounds = Rect3D.Empty;
            int selectedGroup = groupSelector.SelectedIndex - 1;
            int first = Math.Max(0, selectedGroup);
            int end = selectedGroup < 0 ? scene.GroupNumbers.Length : selectedGroup + 1;
            double axis = symbolSize * 0.4;
            var origin = new Point3D();
            var axisEnds = new[] { new Point3D(axis, 0, 0), new Point3D(0, axis, 0), new Point3D(0, 0, axis) };
            var axes = new[] { new Point3DCollection(), new Point3DCollection(), new Point3DCollection() };

            for (int i = 0; i < cameras.Count; i++)
            {
                Matrix3D camera = scene.CameraTransforms[i];
                string coordinates = $"相机 {FormatOrigin(camera)}";
                if (selectedGroup >= 0)
                {
                    Matrix3D? selectedBoard = scene.BoardTransforms[i, selectedGroup];
                    coordinates += selectedBoard.HasValue ? $"\n标定板 {FormatOrigin(selectedBoard.Value)}" : "\n本组无板观测";
                }
                bool visible = cameraSelectors[i].IsChecked == true;
                cameraCoordinates[i].Text = visible ? coordinates : "";
                cameraCoordinates[i].Visibility = visible ? Visibility.Visible : Visibility.Collapsed;
                if (!visible)
                    continue;

                AddCamera(i, camera);
                var edges = new Point3DCollection();
                var marks = new Point3DCollection();
                for (int group = first; group < end; group++)
                {
                    if (!(scene.BoardTransforms[i, group] is Matrix3D board))
                        continue;
                    AddPoints(edges, board, boardEdges);
                    AddPoints(marks, board, scene.BoardMarks);
                    Point3D boardOrigin = board.Transform(origin);
                    for (int j = 0; j < axes.Length; j++)
                    {
                        axes[j].Add(boardOrigin);
                        axes[j].Add(board.Transform(axisEnds[j]));
                    }
                }
                if (marks.Count != 0)
                {
                    view.Children.Add(new LinesVisual3D { Points = edges, Color = cameraColors[i], Thickness = 1.5 });
                    view.Children.Add(new PointsVisual3D { Points = marks, Color = cameraColors[i], Size = 2 });
                }
            }

            Color[] axisColors = { Colors.Tomato, Colors.LimeGreen, Colors.DodgerBlue };
            for (int i = 0; i < axes.Length; i++)
            {
                if (axes[i].Count == 0)
                    continue;
                foreach (Point3D point in axes[i])
                    visibleBounds.Union(point);
                view.Children.Add(new LinesVisual3D { Points = axes[i], Color = axisColors[i], Thickness = 2 });
            }
        }

        /// <summary>
        /// 在真实相机原点绘制着色线框及相机 ID。线框朝向相机局部正 Z 轴，大小由标记区域尺度决定，
        /// 用于指示相机姿态。调用时会将线框端点纳入当前视野范围。
        /// </summary>
        /// <param name="index">相机在本轮数据中的索引，从零开始。</param>
        /// <param name="transform">相机局部毫米坐标到参考相机毫米坐标的变换。</param>
        private void AddCamera(int index, Matrix3D transform)
        {
            double x = symbolSize * 0.6;
            double y = symbolSize * 0.4;
            double z = symbolSize;
            var origin = new Point3D();
            var topLeft = new Point3D(-x, -y, z);
            var topRight = new Point3D(x, -y, z);
            var bottomRight = new Point3D(x, y, z);
            var bottomLeft = new Point3D(-x, y, z);
            var lines = new Point3DCollection();
            AddPoints(lines, transform, new[]
            {
                origin, topLeft, origin, topRight, origin, bottomRight, origin, bottomLeft,
                topLeft, topRight, topRight, bottomRight, bottomRight, bottomLeft, bottomLeft, topLeft
            });
            Color color = cameraColors[index];
            view.Children.Add(new LinesVisual3D { Points = lines, Color = color, Thickness = 2.5 });
            view.Children.Add(new PointsVisual3D { Points = new Point3DCollection { transform.Transform(origin) }, Color = color, Size = 7 });
            var labelPosition = transform.Transform(new Point3D(0, -symbolSize * 0.85, 0));
            visibleBounds.Union(labelPosition);
            view.Children.Add(new BillboardTextVisual3D
            {
                Position = labelPosition, Text = $"相机 {cameras[index].Id}", FontSize = 13, HeightFactor = 0.55,
                HorizontalAlignment = HorizontalAlignment.Right, VerticalAlignment = VerticalAlignment.Bottom,
                Foreground = new SolidColorBrush(color), MaterialType = MaterialType.Emissive
            });
        }

        /// <summary>
        /// 将局部几何点批量变换到参考相机坐标系，追加到对应 Helix 图元，并扩展可见几何的包围盒。
        /// </summary>
        /// <param name="target">属于当前 UI 线程且可写的目标点集合。</param>
        /// <param name="transform">局部坐标到参考相机坐标的刚体变换，两端均用毫米。</param>
        /// <param name="localPoints">按原有顺序读取的局部点。绘制线段时，每两个点组成一条线段。</param>
        private void AddPoints(Point3DCollection target, Matrix3D transform, Point3D[] localPoints)
        {
            foreach (Point3D localPoint in localPoints)
            {
                Point3D referencePoint = transform.Transform(localPoint);
                target.Add(referencePoint);
                visibleBounds.Union(referencePoint);
            }
        }

        /// <summary>
        /// 在保持观察方向时将当前可见相机及板观测纳入视野。按真实几何端点计算范围，
        /// 避免线宽和点大小随屏幕变化影响适配。未勾选相机时保持当前视图。
        /// </summary>
        private void FitView()
        {
            if (!visibleBounds.IsEmpty)
                view.ZoomExtents(visibleBounds, 0);
        }

        /// <summary>提取相机或板的局部原点在参考相机中的坐标，供右侧筛选面板显示。</summary>
        /// <param name="transform">从局部坐标到参考相机坐标的变换，平移已使用毫米。</param>
        /// <returns>按 X、Y、Z 顺序保留两位小数的坐标文本。</returns>
        private static string FormatOrigin(Matrix3D transform)
        {
            return $"({transform.OffsetX:F2}, {transform.OffsetY:F2}, {transform.OffsetZ:F2})";
        }

        /// <summary>按相机顺序分配高亮颜色。相邻索引的色相相差黄金角，便于在深色背景上对照。</summary>
        /// <param name="index">相机在按 ID 升序排列的配置中的非负索引。</param>
        /// <returns>用于该相机线框、标定板标记和筛选色块的不透明颜色。</returns>
        private static Color GetCameraColor(int index)
        {
            // 六个色相区间各占 60 度，轮换时逆向跨过约 137.5 度。
            double hue = (3.15 + index * 3.7082039325) % 6;
            double red = Math.Abs(hue - 3) - 1;
            double green = 2 - Math.Abs(hue - 2);
            double blue = 2 - Math.Abs(hue - 4);
            return Color.FromRgb((byte)(80 + 165 * Math.Max(0, Math.Min(1, red))),
                (byte)(80 + 165 * Math.Max(0, Math.Min(1, green))),
                (byte)(80 + 165 * Math.Max(0, Math.Min(1, blue))));
        }
    }
}
