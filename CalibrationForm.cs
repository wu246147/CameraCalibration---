using System;
using System.Collections.Generic;
using System.ComponentModel;
using System.Globalization;
using System.Linq;
using System.Threading;
using System.Threading.Tasks;
using System.Windows.Forms;
using System.Windows.Forms.Integration;
using System.Windows.Interop;
using HalconDotNet;
using CalibrationVerification;
using MultiCameraCalibration.LaserRefinement;

namespace MultiCameraCalibration
{
    /// <summary>
    /// 提供多相机标定的操作界面。窗体持有相机组、含起始内参的会话、图像组及标定结果。
    /// UI 事件串行提交后台操作，忙碌期间禁止修改、移除和关闭，避免任务仍在使用 HALCON 或相机句柄。
    /// </summary>
    public partial class CalibrationForm : Form
    {
        private readonly List<ImageGroup> imageGroups = new List<ImageGroup>();
        private readonly Dictionary<int, GroupInspection> inspections = new Dictionary<int, GroupInspection>();
        private CalibrationSession session;
        private CameraGroup cameraGroup;
        private CalibrationResult result;
        private bool busy;
        private bool refreshingSelection;
        private int nextGroupNumber = 1;

        /// <summary>控制正常运行时是否提供激光外参微调入口。暂时关闭，恢复时设为真。</summary>
        private static readonly bool LaserRefinementEnabled = false;

        /// <summary>实时预览的停止信号。UI 请求停止后等待已经发出的采集完成，再释放设备或入队。</summary>
        private CancellationTokenSource liveCancellation;

        /// <summary>最后一次已发布到 UI 的完整预览轮次及当轮圆点检测，入队之前由实时预览持有。</summary>
        private ImageGroup livePreview;
        private GroupInspection liveInspection;

        /// <summary>窗口在实时预览期间被关闭时，先停止预览，等后台退出后再次执行关闭。</summary>
        private bool closeAfterLive;

        /// <summary>首次进入微调页签时创建的 WPF 控件，窗体关闭时释放。设计时保持为空。</summary>
        private RefinementPage refinementPage;

        /// <summary>微调页借用了已连接的二维相机。微调断开后恢复原连接，主窗口关闭时直接释放设备。</summary>
        private bool reconnectAfterRefinement;

        /// <summary>微调页持有相机或正在交接原二维连接时为真。</summary>
        private bool RefinementOwnsCameras => reconnectAfterRefinement || refinementPage?.HasConnection == true;

        /// <summary>已有设备或图像时，保持图像和设备对相机 ID 及内参的绑定。</summary>
        private bool ConfigurationLocked => cameraGroup != null || imageGroups.Count > 0 || RefinementOwnsCameras;

        /// <summary>当前图像组，未选中时为空。</summary>
        private ImageGroup SelectedGroup => groupList.SelectedIndex >= 0 ? imageGroups[groupList.SelectedIndex] : null;

        /// <summary>
        /// 创建可由 WinForms 设计器加载的表单。正常运行时绑定二维标定和采集入口，按开关加载微调页签入口。
        /// 设计器保留两页，便于继续编辑布局。
        /// </summary>
        public CalibrationForm()
        {
            InitializeComponent();
            if (LicenseManager.UsageMode == LicenseUsageMode.Designtime)
                return;

            discoverButton.Click += (sender, args) => Run("正在搜索相机…", DiscoverAsync);
            addCameraButton.Click += (sender, args) => AddCamera();
            removeCameraButton.Click += (sender, args) => RemoveCamera();
            browseDescriptorButton.Click += (sender, args) => BrowseDescriptor();
            cameraGrid.CellContentClick += BrowseIntrinsic;
            cameraGrid.CellValueChanged += (sender, args) =>
            {
                if (args.RowIndex >= 0 && args.ColumnIndex != exposureColumn.Index)
                    InvalidateConfiguration();
            };
            cameraGrid.SelectionChanged += (sender, args) => UpdateControls();
            descriptorPath.TextChanged += (sender, args) => OnSharedDescriptorChanged();
            applyButton.Click += (sender, args) => Run("正在应用参数…", ApplyAsync);
            connectButton.Click += (sender, args) => Run("正在连接全部相机…", ConnectAsync);
            disconnectButton.Click += (sender, args) => Run("正在断开相机…", DisconnectAsync);
            captureButton.Click += (sender, args) => Run("正在触发全部相机并检测标定板…", CaptureAsync);
            liveCaptureButton.Click += (sender, args) => ToggleLiveCapture();
            importButton.Click += (sender, args) => ImportImages();
            groupList.SelectedIndexChanged += (sender, args) => OnPreviewSelectionChanged();
            previewCameras.SelectedIndexChanged += (sender, args) => OnPreviewSelectionChanged();
            viewport.SizeChanged += (sender, args) => ShowPreview();
            viewport.Paint += (sender, args) => ShowPreview();
            removeGroupButton.Click += (sender, args) => RemoveGroups(false);
            clearGroupsButton.Click += (sender, args) => RemoveGroups(true);
            saveGroupButton.Click += (sender, args) => SaveImages(false);
            saveAllButton.Click += (sender, args) => SaveImages(true);
            calibrateButton.Click += (sender, args) => Run(optimizeIntrinsicsCheckBox.Checked
                ? "正在联合优化内外参…" : "正在执行固定内参标定…", CalibrateAsync);
            savePosesButton.Click += (sender, args) => SavePoses();
            if (LaserRefinementEnabled)
            {
                calibrationTabs.Selecting += SelectCalibrationTab;
                calibrationTabs.Selected += ActivateCalibrationTab;
            }
            else
            {
                calibrationTabs.TabPages.Remove(refinementTab);
                refinementTab.Dispose();
            }
            statusLabel.Text = "配置至少两台相机的内参与共用标定板描述文件后，可直接打开离线图像组。";
            UpdateControls();
        }

        /// <summary>
        /// 从界面提交一项操作，暂时限制可能冲突的编辑和操作。后台结果回到 UI 线程更新，
        /// 出错时显示操作错误和各设备的具体原因。实时取像结束后恢复挂起的窗体关闭请求。
        /// </summary>
        /// <param name="progress">执行期间显示在状态栏的文字。</param>
        /// <param name="work">在 UI 线程发起的异步操作，阻塞的相机及文件工作由其交给后台。</param>
        private async void Run(string progress, Func<Task> work)
        {
            if (busy)
                return;

            cameraGrid.EndEdit();
            busy = true;
            statusLabel.Text = progress;
            UpdateControls();
            try
            {
                await work();
            }
            catch (Exception ex)
            {
                ReportError(ex);
            }
            finally
            {
                busy = false;
                UpdateControls();
                if (closeAfterLive)
                {
                    closeAfterLive = false;
                    BeginInvoke(new Action(Close));
                }
            }
        }

        /// <summary>
        /// 更新公用参数和二维标定控件的可用性。两页后台操作互斥，实时取像仍可切换预览相机和请求停止。
        /// </summary>
        private void UpdateControls()
        {
            bool refinementBusy = refinementPage?.IsBusy == true;
            bool editSetup = !busy && !refinementBusy && !ConfigurationLocked;
            bool editDescriptor = !busy && !refinementBusy && cameraGroup == null && imageGroups.Count == 0;
            bool selected = groupList.SelectedIndex >= 0;
            bool live = liveCancellation != null;
            cameraGrid.Enabled = !busy && !refinementBusy;
            cameraIdColumn.ReadOnly = !editSetup;
            serialColumn.ReadOnly = !editSetup;
            intrinsicColumn.ReadOnly = !editSetup;
            descriptorPath.ReadOnly = !editDescriptor;
            browseDescriptorButton.Enabled = editDescriptor;
            discoverButton.Enabled = editSetup;
            foundDevices.Enabled = editSetup;
            addCameraButton.Enabled = editSetup;
            removeCameraButton.Enabled = editSetup && cameraGrid.CurrentRow != null;
            applyButton.Enabled = !busy;
            connectButton.Enabled = !busy && cameraGroup == null && !RefinementOwnsCameras;
            disconnectButton.Enabled = !busy && cameraGroup != null;
            captureButton.Enabled = !busy && cameraGroup != null;
            liveCaptureButton.Enabled = live ? !liveCancellation.IsCancellationRequested : !busy && cameraGroup != null;
            liveCaptureButton.Text = "实时取像";
            if (live)
                liveCaptureButton.Text = liveCancellation.IsCancellationRequested ? "正在停止…" : "停止实时取像";
            importButton.Enabled = !busy;
            groupList.Enabled = !busy;
            previewCameras.Enabled = (live && !liveCancellation.IsCancellationRequested) || (!busy && selected);
            removeGroupButton.Enabled = !busy && selected;
            clearGroupsButton.Enabled = !busy && imageGroups.Count > 0;
            saveGroupButton.Enabled = !busy && selected;
            saveAllButton.Enabled = !busy && imageGroups.Count > 0;
            optimizeIntrinsicsCheckBox.Enabled = !busy;
            calibrateButton.Enabled = !busy && inspections.Values.Any(inspection => inspection.IsEligible);
            savePosesButton.Enabled = !busy && result != null;
            bool hasOptimizedIntrinsics = result?.OptimizedIntrinsics != null;
            savePosesButton.Text = hasOptimizedIntrinsics ? "保存内外参" : "保存外参";
            string reference = session == null ? "参考相机取最小 ID" : $"参考相机 ID {session.Cameras[0].Id}";
            string mode = hasOptimizedIntrinsics ? "内外参联调" : "固定内参";
            resultLabel.Text = result == null ? reference : $"{reference}  ·  {mode}  ·  RMS {result.Error:F4} px";
            if (refinementPage != null)
                refinementPage.IsEnabled = !busy;
        }

        /// <summary>在公用描述文件改变后使两页的检测与计算状态失效，保留微调的工作列表。</summary>
        private void OnSharedDescriptorChanged()
        {
            InvalidateConfiguration();
            refinementPage?.SharedDescriptorChanged();
        }

        /// <summary>
        /// 并行工作入口中的相机发现操作，后台枚举设备后更新可选序列号，不改变已填写的配置。
        /// </summary>
        /// <returns>设备列表更新完毕时完成的任务。</returns>
        private async Task DiscoverAsync()
        {
            CameraDevice[] devices = await Task.Run(CameraGroup.Discover);
            foundDevices.DataSource = devices;
            foundDevices.SelectedIndex = devices.Length == 0 ? -1 : 0;
            statusLabel.Text = $"发现 {devices.Length} 台相机。选择设备后可添加配置。";
        }

        /// <summary>
        /// 添加一个可编辑配置。选中的已发现设备会填入序列号，也可继续添加空序列号的离线相机。
        /// 自动编号取最小未使用的正整数，可在表格重设。
        /// </summary>
        private void AddCamera()
        {
            cameraGrid.EndEdit();
            var takenIds = new HashSet<string>(cameraGrid.Rows.Cast<DataGridViewRow>()
                .Select(row => Convert.ToString(row.Cells[cameraIdColumn.Index].Value)?.Trim()));
            int id = 1;
            while (takenIds.Contains(id.ToString(CultureInfo.InvariantCulture)))
                id++;

            var device = foundDevices.SelectedItem as CameraDevice;
            cameraGrid.Rows.Add(id.ToString(CultureInfo.InvariantCulture), device?.Serial ?? "", "", "浏览…", "");
            if (device != null)
                foundDevices.SelectedIndex = foundDevices.SelectedIndex + 1 < foundDevices.Items.Count
                    ? foundDevices.SelectedIndex + 1 : -1;
            InvalidateConfiguration();
        }

        /// <summary>
        /// 移除表格中当前相机配置，并释放旧配置所加载的内参。
        /// </summary>
        private void RemoveCamera()
        {
            if (cameraGrid.CurrentRow == null)
                return;
            cameraGrid.Rows.Remove(cameraGrid.CurrentRow);
            InvalidateConfiguration();
        }

        /// <summary>
        /// 选择全部相机共用的 HALCON 标定板描述文件。
        /// </summary>
        private void BrowseDescriptor()
        {
            using (var dialog = new OpenFileDialog { Filter = "HALCON 标定板描述|*.descr;*.cpd|所有文件|*.*" })
            {
                if (dialog.ShowDialog(this) == DialogResult.OK)
                    descriptorPath.Text = dialog.FileName;
            }
        }

        /// <summary>
        /// 响应相机表中的浏览按钮，为相应行选择独立的 HALCON 内参文件。
        /// </summary>
        /// <param name="sender">触发事件的相机表控件。</param>
        /// <param name="args">包含被点击的相机行和列索引。</param>
        private void BrowseIntrinsic(object sender, DataGridViewCellEventArgs args)
        {
            if (busy || ConfigurationLocked || args.RowIndex < 0 || args.ColumnIndex != browseIntrinsicsColumn.Index)
                return;
            using (var dialog = new OpenFileDialog { Filter = "HALCON 内参文件|*.cal;*.dat|所有文件|*.*" })
            {
                if (dialog.ShowDialog(this) == DialogResult.OK)
                    cameraGrid.Rows[args.RowIndex].Cells[intrinsicColumn.Index].Value = dialog.FileName;
            }
        }

        /// <summary>
        /// 丢弃旧的未锁定会话。修改 ID、序列号或文件路径后，下次操作会按整批配置重新读取文件。
        /// </summary>
        private void InvalidateConfiguration()
        {
            if (ConfigurationLocked)
                return;
            session?.Dispose();
            session = null;
            UpdateControls();
        }

        /// <summary>
        /// 从表格读取并检查每行相机 ID，随后在后台加载内参与标定板描述文件。
        /// 各相机按 ID 映射到固定索引，预览下拉框使用相同顺序。
        /// </summary>
        /// <returns>会话及对应预览选项已准备完成时结束的任务。</returns>
        private async Task EnsureSessionAsync()
        {
            if (session != null)
                return;
            var cameras = new List<CameraInput>();
            foreach (DataGridViewRow row in cameraGrid.Rows)
            {
                if (!int.TryParse(Convert.ToString(row.Cells[cameraIdColumn.Index].Value), out int id) || id < 1)
                    throw new InvalidOperationException($"第 {row.Index + 1} 行的相机 ID 必须是正整数。");
                string serial = Convert.ToString(row.Cells[serialColumn.Index].Value).Trim();
                string path = Convert.ToString(row.Cells[intrinsicColumn.Index].Value).Trim();
                cameras.Add(new CameraInput(id, serial, path));
            }

            string descriptor = descriptorPath.Text.Trim();
            session = await Task.Run(() => new CalibrationSession(cameras, descriptor));
            previewCameras.Items.Clear();
            foreach (CameraInput camera in session.Cameras)
                previewCameras.Items.Add($"相机 {camera.Id}  {camera.Serial}".TrimEnd());
            previewCameras.SelectedIndex = 0;
        }

        /// <summary>
        /// 读取每台相机的可选手动曝光，校验正数及有限范围后供批量连接或更新曝光使用。
        /// </summary>
        /// <returns>按相机 ID 索引的微秒数，空值表示保留原设置。</returns>
        private Dictionary<int, float?> ReadExposures()
        {
            var exposures = new Dictionary<int, float?>();
            foreach (DataGridViewRow row in cameraGrid.Rows)
            {
                int id = int.Parse(Convert.ToString(row.Cells[cameraIdColumn.Index].Value));
                string text = Convert.ToString(row.Cells[exposureColumn.Index].Value).Trim();
                float? exposure = null;
                if (text.Length != 0)
                {
                    if (!float.TryParse(text, NumberStyles.Float, CultureInfo.CurrentCulture, out float value) ||
                        !(value > 0) || float.IsInfinity(value))
                        throw new InvalidOperationException($"相机 {id} 的曝光必须是有效的正数，单位为微秒。");
                    exposure = value;
                }
                exposures.Add(id, exposure);
            }
            return exposures;
        }

        /// <summary>
        /// 应用各相机的固定内参和公共描述文件，并在已连接时将表格内设定的曝光批量下发设备。
        /// </summary>
        /// <returns>本轮参数应用结束时完成的任务。</returns>
        private async Task ApplyAsync()
        {
            if (!ConfigurationLocked)
                InvalidateConfiguration();
            await EnsureSessionAsync();
            var exposures = ReadExposures();
            if (cameraGroup != null)
                await Task.Run(() => cameraGroup.ApplyExposure(exposures));
            statusLabel.Text = $"已应用 {session.Cameras.Count} 台相机的参数。参考相机 ID {session.Cameras[0].Id}。";
        }

        /// <summary>
        /// 整批应用内参与描述文件，然后按配置序列号打开全部相机并启动软件触发采集流。
        /// </summary>
        /// <returns>整组成功打开并成为在线采集来源时完成的任务。</returns>
        private async Task ConnectAsync()
        {
            await EnsureSessionAsync();
            var exposures = ReadExposures();
            cameraGroup = await Task.Run(() => CameraGroup.Connect(session.Cameras, exposures));
            statusLabel.Text = $"已连接 {session.Cameras.Count} 台相机，可触发全部。";
        }

        /// <summary>
        /// 移交相机组到后台释放 SDK 资源，保留当前图像和标定结果供离线查看和保存。
        /// </summary>
        /// <returns>相机组释放完成时结束的任务。</returns>
        private async Task DisconnectAsync()
        {
            CameraGroup connected = cameraGroup;
            cameraGroup = null;
            await Task.Run(connected.Dispose);
            statusLabel.Text = "已断开全部相机。";
        }

        /// <summary>
        /// 对已连接相机执行一次整组触发，图像完整后进行临时模型检测并加入预览列表。
        /// 相机取像失败会关闭整组，以免下次触发读到上一轮残留图像。
        /// </summary>
        /// <returns>本轮图像已检测并显示，或取像故障已清理后结束的任务。</returns>
        private async Task CaptureAsync()
        {
            HImage[] images = await CaptureBoardImagesAsync();
            await AddInspectedGroupsAsync(new[] { new ImageGroup(nextGroupNumber, images) });
        }

        /// <summary>后台执行一轮全相机软件触发。取像失败时关闭会话，清除可能残留的触发和帧。</summary>
        /// <returns>按配置顺序排列的整组 HALCON 图像，调用方接管释放责任。</returns>
        /// <exception cref="InvalidOperationException">取像失败，并已断开相机组。</exception>
        /// <exception cref="AggregateException">取像及连接释放均出现错误。</exception>
        private async Task<HImage[]> CaptureBoardImagesAsync()
        {
            try
            {
                return await Task.Run(cameraGroup.Capture);
            }
            catch (Exception error)
            {
                try
                {
                    await DisconnectAsync();
                }
                catch (Exception releaseError)
                {
                    throw new AggregateException(error, releaseError);
                }
                throw new InvalidOperationException("本轮取像失败，已断开相机组，请重新连接。 " + error.Message, error);
            }
        }

        /// <summary>点击实时取像时启动循环，或请求当前循环在已发出任务结束后停止。</summary>
        private void ToggleLiveCapture()
        {
            if (liveCancellation != null)
            {
                StopLiveCapture();
                return;
            }

            Run("正在启动实时取像…", () =>
            {
                CameraGroup connected = cameraGroup;
                var exposures = ReadExposures();
                return RunLivePreviewAsync(CaptureBoardImagesAsync, () => Task.Run(() => connected.ApplyExposure(exposures)));
            });
        }

        /// <summary>请求停止实时预览并刷新按钮。正在执行的 SDK 取像会继续完成或超时。</summary>
        private void StopLiveCapture()
        {
            liveCancellation.Cancel();
            statusLabel.Text = "正在停止实时取像，等待当前轮处理结束…";
            UpdateControls();
        }

        /// <summary>
        /// 串行取得并检测整轮图像，在 UI 线程用最新一轮替换预览，中间轮次用完即释放。
        /// 停止后只转交最后已显示的图像及其检测结果，停止信号之后返回的图像直接释放。
        /// </summary>
        /// <param name="acquire">取得整轮相机图像的异步操作，完成后将图像所有权交给本方法。</param>
        /// <param name="prepare">开始循环前执行一次的准备操作，例如向各路设备下发曝光。</param>
        /// <returns>停止并处理最后一轮预览后完成的任务，采集异常由界面的任务入口报告。</returns>
        /// <remarks>在窗体 UI 线程发起，由主窗口锁定会话。调用期间能够切换预览相机并请求停止。</remarks>
        private async Task RunLivePreviewAsync(Func<Task<HImage[]>> acquire, Func<Task> prepare)
        {
            int followingNumber = checked(nextGroupNumber + 1);
            using (var stop = new CancellationTokenSource())
            {
                liveCancellation = stop;
                try
                {
                    UpdateControls();
                    ShowPreview();
                    await prepare();
                    while (!stop.IsCancellationRequested)
                    {
                        ImageGroup captured = new ImageGroup(nextGroupNumber, await acquire());
                        try
                        {
                            if (stop.IsCancellationRequested)
                                break;
                            ImageGroup frame = captured;
                            GroupInspection inspection = (await Task.Run(() => session.Inspect(new[] { frame })))[frame.Number];
                            if (stop.IsCancellationRequested)
                                break;

                            // 先更新 UI 线程持有的引用，再释放上一轮，当前画面与检测结果始终属于同一轮。
                            ImageGroup previous = livePreview;
                            livePreview = captured;
                            liveInspection = inspection;
                            captured = null;
                            previous?.Dispose();
                            ShowPreview();
                            statusLabel.Text = $"实时取像 · {inspection.UsableCameraCount}/{session.Cameras.Count} 路检测到标定板";
                        }
                        finally
                        {
                            captured?.Dispose();
                        }
                    }
                }
                finally
                {
                    liveCancellation = null;
                    ImageGroup displayed = livePreview;
                    GroupInspection inspection = liveInspection;
                    livePreview = null;
                    liveInspection = null;
                    if (stop.IsCancellationRequested && displayed != null)
                    {
                        AppendInspectedGroups(new[] { displayed },
                            new Dictionary<int, GroupInspection> { { displayed.Number, inspection } }, followingNumber);
                        statusLabel.Text = $"已停止实时取像，第 {displayed.Number} 组已加入队列（{inspection.UsableCameraCount}/{session.Cameras.Count} 路检测通过）。";
                    }
                    else
                    {
                        displayed?.Dispose();
                        ShowPreview();
                        if (stop.IsCancellationRequested)
                            statusLabel.Text = "已停止实时取像，尚未显示完整轮次。";
                    }
                }
            }
        }

        /// <summary>
        /// 选择包含各相机子目录的图像批次，在后台加载内参及描述文件、配对图像并逐组检测。
        /// 可在 UI 线程直接从未连接状态发起，导入成功后可用图像组进入标定队列。
        /// </summary>
        private void ImportImages()
        {
            string folder = ChooseFolder("选择包含各相机图像子目录的批次目录，例如“标定图像-…”");
            if (folder == null)
                return;
            Run("正在配对并检测离线图像…", async () =>
            {
                await EnsureSessionAsync();
                List<ImageGroup> imported = await Task.Run(() => CalibrationFiles.LoadImages(folder, session.Cameras, nextGroupNumber));
                await AddInspectedGroupsAsync(imported);
            });
        }

        /// <summary>
        /// 在独立的临时 HALCON 模型里检测新图像，保留缺图或检测失败的组供用户查看。
        /// 至少两台相机检测通过时将该组计入可用摆位。异常时释放尚未进入会话的图像。
        /// </summary>
        /// <param name="newGroups">本轮采集或导入的图像组，允许缺图，所有权转移到此方法。</param>
        /// <returns>新图像已检测并显示时结束的任务。</returns>
        private async Task AddInspectedGroupsAsync(IReadOnlyList<ImageGroup> newGroups)
        {
            Dictionary<int, GroupInspection> checkedGroups;
            int followingNumber;
            try
            {
                followingNumber = checked(nextGroupNumber + newGroups.Count);
                checkedGroups = await Task.Run(() => session.Inspect(newGroups));
            }
            catch
            {
                foreach (ImageGroup group in newGroups)
                    group.Dispose();
                throw;
            }

            AppendInspectedGroups(newGroups, checkedGroups, followingNumber);
        }

        /// <summary>将已检测图像和对应结果一起加入会话并定位到第一组。有可用观测时使旧求解结果失效。</summary>
        /// <param name="newGroups">同一会话中未入队的图像组，调用后由窗体拥有。</param>
        /// <param name="checkedGroups">按组编号索引的当前会话检测结果，须覆盖所有新增组。</param>
        /// <param name="followingNumber">新增组之后的下一个正整数编号。</param>
        /// <remarks>仅在 UI 线程调用。调用期间保留图像及其检测状态，不重复执行 HALCON 检测。</remarks>
        private void AppendInspectedGroups(IReadOnlyList<ImageGroup> newGroups,
            IReadOnlyDictionary<int, GroupInspection> checkedGroups, int followingNumber)
        {
            int firstIndex = imageGroups.Count;
            nextGroupNumber = followingNumber;
            imageGroups.AddRange(newGroups);
            foreach (var item in checkedGroups)
                inspections.Add(item.Key, item.Value);
            if (checkedGroups.Values.Any(inspection => inspection.IsEligible))
                InvalidateResult();
            RefreshGroupList(firstIndex);
            ShowPreview();
            statusLabel.Text = $"新增 {newGroups.Count} 组，{checkedGroups.Values.Count(inspection => inspection.IsEligible)} 组可用于标定。";
        }

        /// <summary>
        /// 用户切换图像组或预览相机时，对当前组重新执行独立检测，更新预览及可标定状态。
        /// 若参加求解的相机集合变化，则撤销旧结果。程序刷新列表时会跳过重复事件。
        /// </summary>
        private void OnPreviewSelectionChanged()
        {
            if (liveCancellation != null)
            {
                ShowPreview();
                return;
            }

            if (busy || refreshingSelection || SelectedGroup == null)
                return;
            ImageGroup group = SelectedGroup;
            int selectedIndex = groupList.SelectedIndex;
            Run($"正在检测第 {group.Number} 组…", async () =>
            {
                ShowPreview();
                GroupInspection latest = (await Task.Run(() => session.Inspect(new[] { group })))[group.Number];
                GroupInspection previous = inspections[group.Number];
                if ((previous.IsEligible || latest.IsEligible) &&
                    previous.Observations.Where((observation, index) =>
                        (observation != null) != (latest.Observations[index] != null)).Any())
                    InvalidateResult();
                inspections[group.Number] = latest;
                RefreshGroupList(selectedIndex);
                ShowPreview();
                statusLabel.Text = latest.IsEligible ? $"第 {group.Number} 组有 {latest.UsableCameraCount} 台相机检测通过，可用于标定。" :
                    $"第 {group.Number} 组只有 {latest.UsableCameraCount} 台相机检测通过，不参与标定。";
            });
        }

        /// <summary>
        /// 根据逐相机的检测结果显示各组的通过数量和标定状态，恢复所选组并屏蔽中间切换事件。
        /// </summary>
        /// <param name="selectedIndex">要选中的列表索引，传入 -1 时清除选择。</param>
        private void RefreshGroupList(int selectedIndex)
        {
            refreshingSelection = true;
            groupList.BeginUpdate();
            try
            {
                groupList.Items.Clear();
                foreach (ImageGroup group in imageGroups)
                {
                    GroupInspection inspection = inspections[group.Number];
                    string state = inspection.IsEligible ? "可用于标定" : "不参与标定";
                    groupList.Items.Add($"第 {group.Number:D3} 组   ·   {inspection.UsableCameraCount}/{session.Cameras.Count} 路通过   ·   {state}");
                }
                if (selectedIndex >= 0 && selectedIndex < imageGroups.Count)
                    groupList.SelectedIndex = selectedIndex;
            }
            finally
            {
                groupList.EndUpdate();
                refreshingSelection = false;
            }
        }

        /// <summary>
        /// 在实时取像时绘制最新显示轮次，否则使用队列中的选中组。板上圆点和坐标轴来自同一轮检测，
        /// 缺图时清空画面，详情仍显示各路的检测结果。
        /// 仅在 UI 线程调用，图像须由当前会话继续持有。
        /// </summary>
        private void ShowPreview()
        {
            if (refreshingSelection || !viewport.IsHandleCreated || viewport.Width < 1 || viewport.Height < 1)
                return;

            HWindow window = viewport.HalconWindow;
            window.ClearWindow();
            bool live = liveCancellation != null;
            ImageGroup group = live ? livePreview : SelectedGroup;
            int index = previewCameras.SelectedIndex;
            if (group == null || index < 0)
            {
                inspectionDetails.Clear();
                return;
            }

            GroupInspection inspection = live ? liveInspection : inspections[group.Number];
            string text = string.Join(Environment.NewLine, session.Cameras.Select((camera, i) =>
                inspection.Observations[i] != null ? $"相机 {camera.Id}：检测通过，{inspection.Observations[i].Rows.Length} 个标定点。" :
                $"相机 {camera.Id}：{inspection.Errors[i]}"));
            if (inspectionDetails.Text != text)
                inspectionDetails.Text = text;

            HImage image = group.Images[index];
            if (image == null)
                return;
            image.GetImageSize(out int width, out int height);
            double scale = Math.Max((double)width / viewport.Width, (double)height / viewport.Height);
            int extraColumns = (int)Math.Ceiling(Math.Max(0, scale * viewport.Width - width) / 2);
            int extraRows = (int)Math.Ceiling(Math.Max(0, scale * viewport.Height - height) / 2);
            window.SetPart(-extraRows, -extraColumns, height - 1 + extraRows, width - 1 + extraColumns);
            window.DispObj(image);
            Observation observation = inspection.Observations[index];
            if (observation != null)
            {
                using (var rows = new HTuple(observation.Rows))
                using (var columns = new HTuple(observation.Columns))
                {
                    HOperatorSet.GenCrossContourXld(out HObject crosses, rows, columns, 10, Math.PI / 4);
                    using (crosses)
                    {
                        window.SetColor("yellow");
                        window.DispObj(crosses);
                    }
                }
                window.SetColor("green");
                for (int end = 1; end <= 2; end++)
                {
                    window.DispLine(observation.AxisRows[0], observation.AxisColumns[0],
                        observation.AxisRows[end], observation.AxisColumns[end]);
                    window.SetTposition((int)observation.AxisRows[end], (int)observation.AxisColumns[end]);
                    window.WriteString(end == 1 ? "X" : "Y");
                }
            }
        }

        /// <summary>
        /// 从内存移除选中组或全部组并释放对应图像。若标定使用过被移除的合格组，撤销上一轮结果。
        /// 删除后若预览切到其他图像组，重新进行预览检测。
        /// </summary>
        /// <param name="all">为真时移除全部组，其他情况只移除当前选项。</param>
        private void RemoveGroups(bool all)
        {
            int index = groupList.SelectedIndex;
            ImageGroup[] removed = all ? imageGroups.ToArray() : new[] { imageGroups[index] };
            if (removed.Any(group => inspections[group.Number].IsEligible))
                InvalidateResult();
            foreach (ImageGroup group in removed)
            {
                imageGroups.Remove(group);
                inspections.Remove(group.Number);
                group.Dispose();
            }
            RefreshGroupList(Math.Min(index, imageGroups.Count - 1));
            UpdateControls();
            if (SelectedGroup != null)
                OnPreviewSelectionChanged();
            else
            {
                ShowPreview();
                statusLabel.Text = $"已移除 {removed.Length} 个图像组。";
            }
        }

        /// <summary>
        /// 保存当前选中组或整个图像列表。写盘保留已有原图，包括检测失败的图像，跳过各组的缺图相机。
        /// </summary>
        /// <param name="all">为真时保存所有图像组，其他情况只保存选中组。</param>
        private void SaveImages(bool all)
        {
            string folder = ChooseFolder("选择图像批次的保存位置");
            if (folder == null)
                return;
            IReadOnlyList<ImageGroup> groups = all ? imageGroups.ToArray() : new[] { SelectedGroup };
            Run("正在保存图像…", async () =>
            {
                string path = await Task.Run(() => CalibrationFiles.SaveImages(folder, session.Cameras, groups));
                statusLabel.Text = $"已保存 {groups.Count} 个图像组到 {path}";
            });
        }

        /// <summary>
        /// 在 UI 线程记录本轮图像组和模式，由后台使用现有逐相机检测结果选择合格观测，
        /// 核对共视关系后进入求解。成功时按实际使用的组数刷新状态并打开三维对话框。
        /// </summary>
        /// <returns>三维对话框关闭后完成的任务。后台求解失败时由界面的任务入口报告错误。</returns>
        private async Task CalibrateAsync()
        {
            ImageGroup[] groups = imageGroups.ToArray();
            bool optimizeIntrinsics = optimizeIntrinsicsCheckBox.Checked;
            CalibrationResult solved = await Task.Run(() => session.Calibrate(groups, inspections, optimizeIntrinsics));
            InvalidateResult();
            result = solved;
            int accepted = solved.Scene.GroupNumbers.Length;
            statusLabel.Text = $"标定完成，使用 {accepted} 组，跳过 {groups.Length - accepted} 组。RMS {result.Error:F4} px。";
            var window = new CalibrationSceneWindow(session.Cameras, solved);
            new WindowInteropHelper(window) { Owner = Handle };
            window.ShowDialog();
        }

        /// <summary>
        /// 选择输出父目录并在后台导出最近成功求解的位姿和说明。该轮若含优化内参，则一并导出，
        /// 因此随后修改界面上的求解选项也不会改变已完成结果的内容。
        /// </summary>
        private void SavePoses()
        {
            CalibrationResult solved = result;
            string files = solved.OptimizedIntrinsics == null ? "外参" : "内外参";
            string folder = ChooseFolder($"选择{files}文件的保存位置");
            if (folder == null)
                return;
            Run($"正在保存{files}…", async () =>
            {
                string path = await Task.Run(() => CalibrationFiles.SavePoses(folder, session.Cameras, solved));
                statusLabel.Text = $"{files}已保存到 {path}";
            });
        }

        /// <summary>
        /// 两页任何一方有后台操作时保持当前页签，确保设备和借用的 HALCON 参数不会在操作期间切换。
        /// </summary>
        /// <param name="sender">主窗口页签控件。</param>
        /// <param name="e">即将选择的页签，工作未完成时取消切换。</param>
        private void SelectCalibrationTab(object sender, TabControlCancelEventArgs e)
        {
            e.Cancel = busy || refinementPage?.IsBusy == true;
        }

        /// <summary>
        /// 运行时首次进入微调页时嵌入 WPF 控件，之后切换页签时同步二维标定结果。
        /// 微调设备可在页签间保持连接，此时二维页暂停占用同一设备。
        /// </summary>
        /// <param name="sender">主窗口页签控件。</param>
        /// <param name="e">已选中的页签。</param>
        private void ActivateCalibrationTab(object sender, TabControlEventArgs e)
        {
            if (e.TabPage != refinementTab)
            {
                UpdateControls();
                if (RefinementOwnsCameras)
                    statusLabel.Text = "相机当前由激光外参微调页使用，可在微调页断开。";
                ShowPreview();
                return;
            }

            cameraGrid.EndEdit();
            if (refinementPage == null)
            {
                var page = new RefinementPage();
                page.InitializeRuntime(this, ReadRefinementBindings, () => descriptorPath.Text.Trim(), UpdateControls,
                    ReleaseForRefinementAsync, RestoreAfterRefinementAsync);
                var host = new ElementHost { Name = "refinementHost", Dock = DockStyle.Fill, Child = page };
                refinementTab.Controls.Add(host);
                host.BringToFront();
                refinementLayoutHint.Hide();
                refinementPage = page;
            }
            refinementPage.SetCalibrationContext(session, result);
            UpdateControls();
        }

        /// <summary>将已连接的二维设备交给微调页，并记录是否需要在微调断开后恢复。</summary>
        /// <returns>二维设备全部释放后完成的任务，清理错误交由微调页显示。</returns>
        private async Task ReleaseForRefinementAsync()
        {
            if (cameraGroup == null)
                return;
            reconnectAfterRefinement = true;
            await DisconnectAsync();
        }

        /// <summary>微调释放设备后按需恢复原二维会话，再按新的设备状态刷新两页控件。</summary>
        /// <returns>恢复尝试结束时完成的任务，连接错误交由微调页显示。</returns>
        private async Task RestoreAfterRefinementAsync()
        {
            try
            {
                if (reconnectAfterRefinement)
                    await ConnectAsync();
            }
            finally
            {
                reconnectAfterRefinement = false;
                UpdateControls();
            }
        }

        /// <summary>
        /// 按微调参数的相机编号匹配主窗口填写的硬件序列号，在设备交接前检查缺失或重复绑定。
        /// </summary>
        /// <param name="cameras">已加载的微调相机，按实际采集数组的顺序排列。</param>
        /// <returns>与微调相机逐项对应的设备配置。微调页独立提供板图和激光图曝光。</returns>
        /// <exception cref="InvalidOperationException">缺少序列号、编号或序列号重复。</exception>
        private CameraInput[] ReadRefinementBindings(VerificationCamera[] cameras)
        {
            var serials = new Dictionary<int, string>();
            foreach (DataGridViewRow row in cameraGrid.Rows)
            {
                if (!int.TryParse(Convert.ToString(row.Cells[cameraIdColumn.Index].Value), out int id) || id <= 0)
                    throw new InvalidOperationException($"主窗口第 {row.Index + 1} 行的相机 ID 须为正整数。");
                if (serials.ContainsKey(id))
                    throw new InvalidOperationException($"主窗口的相机 ID {id} 重复。");
                serials.Add(id, Convert.ToString(row.Cells[serialColumn.Index].Value).Trim());
            }

            CameraInput[] inputs = cameras.Select(camera =>
            {
                if (!serials.TryGetValue(camera.Id, out string serial) || serial.Length == 0)
                    throw new InvalidOperationException($"请在主窗口为相机 {camera.Id} 绑定设备序列号。");
                return new CameraInput(camera.Id, serial, camera.IntrinsicPath);
            }).ToArray();
            if (inputs.Select(camera => camera.Serial).Distinct(StringComparer.OrdinalIgnoreCase).Count() != inputs.Length)
                throw new InvalidOperationException("参与微调的各相机须绑定不同的设备序列号。");
            return inputs;
        }

        /// <summary>
        /// 释放旧的内外参并清空结果。有效图像组变化时，下次需针对当前队列重新求解。
        /// </summary>
        private void InvalidateResult()
        {
            result?.Dispose();
            result = null;
        }

        /// <summary>
        /// 打开已有目录选择对话框。
        /// </summary>
        /// <param name="description">向用户说明本次要选择哪个目录的文字。</param>
        /// <returns>选中的完整目录路径，取消时为空。</returns>
        private string ChooseFolder(string description)
        {
            using (var dialog = new FolderBrowserDialog { Description = description })
                return dialog.ShowDialog(this) == DialogResult.OK ? dialog.SelectedPath : null;
        }

        /// <summary>
        /// 显示批量任务产生的具体错误。合并异常逐项展开，以便定位不同设备的错误码。
        /// </summary>
        /// <param name="error">界面操作捕获的异常，允许包含多个相机或清理步骤的失败。</param>
        private void ReportError(Exception error)
        {
            string message = error is AggregateException multiple
                ? string.Join(Environment.NewLine, multiple.Flatten().InnerExceptions.Select(item => item.Message))
                : error.Message;
            if (!(error is AggregateException) && error.InnerException is AggregateException inner)
                message += Environment.NewLine + string.Join(Environment.NewLine, inner.Flatten().InnerExceptions.Select(item => item.Message));
            statusLabel.Text = message;
            MessageBox.Show(this, message, "多相机标定", MessageBoxButtons.OK, MessageBoxIcon.Error);
        }

        /// <summary>
        /// 两页后台工作持有资源时延后关闭窗体。微调实时停止后跳过成组取像，关闭前检查是否还有未归档的摆位。
        /// </summary>
        /// <param name="e">窗体关闭事件参数，活动任务存在时取消本次关闭。</param>
        protected override void OnFormClosing(FormClosingEventArgs e)
        {
            if (refinementPage?.IsBusy == true)
            {
                e.Cancel = true;
                refinementPage.StopLiveForClose();
            }
            if (busy)
            {
                e.Cancel = true;
                if (liveCancellation != null)
                {
                    closeAfterLive = true;
                    if (!liveCancellation.IsCancellationRequested)
                        StopLiveCapture();
                }
                else
                {
                    statusLabel.Text = "当前操作尚未完成。";
                }
            }
            if (!e.Cancel && refinementPage?.ConfirmDiscardUnsaved() == false)
                e.Cancel = true;
            base.OnFormClosing(e);
        }

        /// <summary>
        /// 关闭窗体时释放微调页、两页的相机资源、外参、原图和会话内参。
        /// 即使设备释放报错，也继续清理剩余资源。
        /// </summary>
        /// <param name="e">已结束的窗体关闭事件参数。</param>
        protected override void OnFormClosed(FormClosedEventArgs e)
        {
            try
            {
                try { refinementPage?.Dispose(); }
                finally { cameraGroup?.Dispose(); }
            }
            catch (Exception ex)
            {
                ReportError(ex);
            }
            finally
            {
                InvalidateResult();
                foreach (ImageGroup group in imageGroups)
                    group.Dispose();
                session?.Dispose();
                base.OnFormClosed(e);
            }
        }
    }
}
