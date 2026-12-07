// Strings.cs -- every text the user sees, in English and Chinese.  Saved as
// UTF-8 with a BOM; build.sh refuses to build if it is not valid UTF-8.
//
// Zh picks the language: Program.Main sets it from the Windows display
// language, and the language box in the window changes it.  Errors from the
// USB and firmware layers (Hid.cs, Flasher.cs, Firmware.cs) are diagnostics
// and stay in English.

namespace EA9Updater
{
    static class S
    {
        public static bool Zh;

        static string T(string en, string zh) { return Zh ? zh : en; }

        // ---- main window
        public static string Title { get { return T("Community EA9 Firmware Updater: v{0}.{1}.{2}",
                                                    "Community EA9 固件更新工具：v{0}.{1}.{2}"); } }
        public static string ReleaseNotes { get { return T("Release notes", "更新说明"); } }
        public static string NotesUnavailable { get { return T("(release notes unavailable: {0})",
                                                               "（无法读取更新说明：{0}）"); } }
        public static string Adapter { get { return T("Adapter", "转接环"); } }
        public static string WriteFirmware { get { return T("Write firmware", "写入固件"); } }

        // ---- adapter and status line
        public static string Checking { get { return T("Checking...", "正在检查…"); } }
        public static string NotConnected { get { return T("Not connected", "未连接"); } }
        public static string NotResponding { get { return T("Not responding", "无响应"); } }
        public static string Connected { get { return T("Connected, bootloader version {0}.{1}.{2}",
                                                        "已连接，引导程序版本 {0}.{1}.{2}"); } }
        public static string FirmwareWritten { get { return T("Firmware written", "固件已写入"); } }
        public static string LookingForAdapter { get { return T("Looking for the adapter...",
                                                                "正在查找转接环…"); } }
        public static string Damaged { get { return T("This updater is damaged and cannot write: {0}",
                                                      "此更新工具已损坏，无法写入：{0}"); } }
        public static string PleaseConnect { get { return T("Please connect the adapter to this computer by USB.",
                                                            "请用 USB 线将转接环连接到这台电脑。"); } }
        public static string AdapterFound { get { return T("Adapter found, reading its version...",
                                                           "已找到转接环，正在读取版本…"); } }
        public static string NoAnswer { get { return T("The adapter did not answer ({0}). Unplug it and plug it in again.",
                                                       "转接环没有响应（{0}）。请拔下后重新插上。"); } }
        public static string ReadyToWrite { get { return T("Ready to write firmware {0}.{1}.{2}.",
                                                           "可以写入固件 {0}.{1}.{2}。"); } }
        public static string LookingFailed { get { return T("Looking for the adapter failed: {0}",
                                                            "查找转接环失败：{0}"); } }
        public static string Preparing { get { return T("Found the adapter (bootloader record {0}.{1}.{2}). Preparing...",
                                                        "已找到转接环（引导程序记录 {0}.{1}.{2}），正在准备…"); } }
        public static string Writing { get { return T("Writing firmware...", "正在写入固件…"); } }
        public static string Done { get { return T("Done. Unplug the USB cable.", "完成。请拔下 USB 线。"); } }
        public static string Failed { get { return T("Failed: {0}", "失败：{0}"); } }

        // ---- dialogs
        public static string ConfirmPlain { get { return T(
            "The firmware will now be written to the adapter.\n" +
            "Do not unplug the USB cable or close this window until it finishes.",
            "即将把固件写入转接环。\n写入完成前，请勿拔下 USB 线，也不要关闭本窗口。"); } }
        public static string Success { get { return T(
            "The firmware was written successfully.\n\nUnplug the USB cable now.",
            "固件写入成功。\n\n现在请拔下 USB 线。"); } }
        public static string WriteFailed { get { return T("Writing the firmware failed.\n\n{0}",
                                                          "固件写入失败。\n\n{0}"); } }
        public static string NotFound { get { return T(
            "The adapter was not found.\n\nConnect it to this computer's USB port.",
            "未找到转接环。\n\n请将它连接到这台电脑的 USB 接口。"); } }
        public static string PleaseWait { get { return T("Please wait until the firmware has been written.",
                                                         "请等待固件写入完成。"); } }
    }
}
