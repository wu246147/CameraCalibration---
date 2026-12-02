using System;
using System.IO;
using System.Windows.Forms;

namespace MultiCameraCalibration
{
    /// <summary>
    /// 提供标定软件的入口，并在加载相机 SDK 及 HALCON 前配置当前进程的运行库搜索路径。
    /// </summary>
    internal static class Program
    {
        /// <summary>
        /// 在 STA 线程启动 WinForms，并优先搜索已安装的 x64 相机和 HALCON 运行库。
        /// </summary>
        /// <remarks>运行库路径仅作用于当前进程。界面退出后由窗体释放图像和相机资源。</remarks>
        [STAThread]
        private static void Main()
        {
            string mvs = Path.Combine(Environment.GetFolderPath(Environment.SpecialFolder.CommonProgramFilesX86),
                "MVS", "Runtime", "Win64_x64");
            string halconRoot = Environment.GetEnvironmentVariable("HALCONROOT");
            string bin = string.IsNullOrWhiteSpace(halconRoot)
                ? string.Empty : Path.Combine(halconRoot, "bin", "x64-win64");
            string nativePath = Environment.GetEnvironmentVariable("PATH");
            foreach (string path in new[] { bin, mvs })
            {
                if (Directory.Exists(path))
                    nativePath = path + Path.PathSeparator + nativePath;
            }
            Environment.SetEnvironmentVariable("PATH", nativePath);

            Application.EnableVisualStyles();
            Application.SetCompatibleTextRenderingDefault(false);
            Application.Run(new CalibrationForm());
        }
    }
}
