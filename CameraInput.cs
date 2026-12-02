namespace MultiCameraCalibration
{
    /// <summary>
    /// 保存单台相机的固定配置。ID 用于分组及命名，序列号用于绑定实体设备，
    /// 内参路径指向该相机在当前光学条件下取得的标定文件。构造后各字段保持只读。
    /// </summary>
    internal sealed class CameraInput
    {
        /// <summary>用户指定的正整数相机 ID，同一任务内唯一。</summary>
        public readonly int Id;

        /// <summary>用于连接的硬件序列号。离线使用允许为空字符串。</summary>
        public readonly string Serial;

        /// <summary>相机内参文件的完整路径。</summary>
        public readonly string IntrinsicPath;

        /// <summary>
        /// 保存相机身份和内参路径，供设备绑定、采集分组和标定参数读取使用。
        /// </summary>
        /// <param name="id">同一任务内唯一的正整数相机 ID。</param>
        /// <param name="serial">硬件序列号。离线任务传空字符串。</param>
        /// <param name="intrinsicPath">相机内参文件完整路径。</param>
        public CameraInput(int id, string serial, string intrinsicPath)
        {
            Id = id;
            Serial = serial;
            IntrinsicPath = intrinsicPath;
        }
    }
}
