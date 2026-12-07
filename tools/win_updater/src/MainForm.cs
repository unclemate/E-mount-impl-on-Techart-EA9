// MainForm.cs -- the one window: release notes and a button that writes the
// firmware.  The firmware carries its own lens presets and hardware version
// (the camera's aperture dial sets both), so the updater only flashes.
// Laid out in code (no designer), so it builds on Linux.  spec.md section 4.
using System;
using System.Drawing;
using System.Linq;
using System.Threading.Tasks;
using System.Windows.Forms;
namespace EA9Updater
{
    sealed class MainForm : Form
    {
        readonly Firmware fw;
        readonly ComboBox language;
        readonly Label notesLabel;
        readonly TextBox notes;
        readonly Label deviceLabel;
        readonly Button writeButton;
        readonly ProgressBar bar;
        readonly Label status;
        readonly Label device;
        readonly Timer poll = new Timer { Interval = 2000 };
        bool busy;
        bool polling;
        bool deviceOk;      // the adapter on USB answered CHECK
        // The adapter and status lines, kept as functions so a language
        // switch can say the same thing again in the other language.
        Func<string> deviceText = () => "";
        Func<string> statusText = () => "";
        // The adapter's device path at the last poll, null if absent, or
        // NotPolled to force the next poll to act even if nothing changed.
        const string NotPolled = "?";
        string seenPath = NotPolled;
        public MainForm()
        {
            Font = SystemFonts.MessageBoxFont;
            AutoScaleMode = AutoScaleMode.Font;
            StartPosition = FormStartPosition.CenterScreen;
            // 1008 x 520, but never taller or wider than the screen's work
            // area (a 1366 x 768 laptop has about 730 px of it); the release
            // notes take what height is left.
            var work = Screen.PrimaryScreen.WorkingArea.Size;
            ClientSize = new Size(Math.Min(1008, work.Width - 40), Math.Min(520, work.Height - 60));
            MinimumSize = new Size(680, 420);
            var t = new TableLayoutPanel {
                Dock = DockStyle.Fill,
                ColumnCount = 2,
                RowCount = 5,
                Padding = new Padding(12),
            };
            t.ColumnStyles.Add(new ColumnStyle(SizeType.AutoSize));
            t.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 100));
            t.RowStyles.Add(new RowStyle(SizeType.AutoSize));         // 0 notes label
            t.RowStyles.Add(new RowStyle(SizeType.Percent, 100));     // 1 notes
            t.RowStyles.Add(new RowStyle(SizeType.AutoSize));         // 2 adapter
            t.RowStyles.Add(new RowStyle(SizeType.AutoSize));         // 3 button + bar
            t.RowStyles.Add(new RowStyle(SizeType.AutoSize));         // 4 status
            notesLabel = new Label { AutoSize = true, Anchor = AnchorStyles.Left | AnchorStyles.Bottom,
                                     Margin = new Padding(3, 0, 3, 3) };
            t.Controls.Add(notesLabel, 0, 0);
            // The language box: not translated, each name in its own language.
            language = new ComboBox { DropDownStyle = ComboBoxStyle.DropDownList,
                                      Anchor = AnchorStyles.Right, Margin = new Padding(3, 0, 3, 3) };
            language.Items.Add("English");
            language.Items.Add("中文");
            language.SelectedIndex = S.Zh ? 1 : 0;
            // Wide enough for the longer name plus the drop-down button.
            language.Width = new[] { "English", "中文" }
                .Max(n => TextRenderer.MeasureText(n, Font).Width)
                + SystemInformation.VerticalScrollBarWidth + 24;
            language.SelectedIndexChanged += (s, e) => {
                S.Zh = language.SelectedIndex == 1;
                ApplyText();
            };
            t.Controls.Add(language, 1, 0);
            notes = new TextBox {
                Multiline = true,
                ReadOnly = true,
                ScrollBars = ScrollBars.Vertical,
                WordWrap = true,
                Dock = DockStyle.Fill,
                BackColor = SystemColors.Window,
                TabStop = false,
            };
            t.Controls.Add(notes, 0, 1);
            t.SetColumnSpan(notes, 2);

            device = new Label { AutoSize = true, Anchor = AnchorStyles.Left,
                                 Margin = new Padding(3, 8, 3, 8) };
            deviceLabel = FieldLabel();
            t.Controls.Add(deviceLabel, 0, 2);
            t.Controls.Add(device, 1, 2);
            writeButton = new Button { AutoSize = true,
                                       Padding = new Padding(8, 2, 8, 2) };
            writeButton.Click += OnWrite;
            bar = new ProgressBar { Dock = DockStyle.Fill, Minimum = 0, Maximum = 100 };
            t.Controls.Add(writeButton, 0, 3);
            t.Controls.Add(bar, 1, 3);
            status = new Label { AutoSize = true, Margin = new Padding(3, 6, 3, 0) };
            t.Controls.Add(status, 0, 4);
            t.SetColumnSpan(status, 2);
            Controls.Add(t);
            AcceptButton = writeButton;
            try {
                fw = Firmware.LoadEmbedded();
                // Writing stays off until a poll has found the adapter.
                writeButton.Enabled = false;
                SetDevice(() => S.Checking);
                Say(() => S.LookingForAdapter);
            } catch (Exception ex) {
                writeButton.Enabled = false;
                Say(() => string.Format(S.Damaged, ex.Message), true);
            }
            ApplyText();
        }
        // Every text in the window, in the current language (S.Zh).  Run at
        // start and on a language switch; what the user typed is kept.
        void ApplyText()
        {
            SuspendLayout();
            Text = string.Format(S.Title, Firmware.DeclaredVersion[0], Firmware.DeclaredVersion[1],
                                 Firmware.DeclaredVersion[2]);
            notesLabel.Text = S.ReleaseNotes;
            try {
                notes.Text = Firmware.LoadChangelog().Replace("\r\n", "\n").Replace("\n", "\r\n");
            } catch (Exception ex) {
                notes.Text = string.Format(S.NotesUnavailable, ex.Message);
            }
            deviceLabel.Text = S.Adapter;
            writeButton.Text = S.WriteFirmware;
            device.Text = deviceText();
            status.Text = statusText();
            ResumeLayout(true);
        }
        static Label FieldLabel()
        {
            return new Label { AutoSize = true, Anchor = AnchorStyles.Left,
                               Margin = new Padding(3, 8, 12, 8) };
        }

        // The status line; problems the user must act on are shown in red.
        void Say(Func<string> text, bool problem = false)
        {
            statusText = text;
            status.Text = text();
            status.ForeColor = problem ? Color.FromArgb(0xC0, 0x00, 0x00) : SystemColors.ControlText;
        }

        void SetDevice(Func<string> text)
        {
            deviceText = text;
            device.Text = text();
        }

        async void OnWrite(object sender, EventArgs e)
        {
            if (MessageBox.Show(this, S.ConfirmPlain, Text, MessageBoxButtons.OKCancel, MessageBoxIcon.Information) != DialogResult.OK) {
                return;
            }
            byte[] image = fw.Image();

            SetBusy(true);
            bar.Value = 0;
            var progress = new Progress<int>(p => bar.Value = p);
            var say = new Progress<Func<string>>(s => Say(s));
            try {
                await Task.Run(() => Run(image, progress, say));
                bar.Value = 100;
                // No second write until the adapter is unplugged and comes
                // back: the poll sees the same path and does not re-enable.
                deviceOk = false;
                SetDevice(() => S.FirmwareWritten);
                Say(() => S.Done);
                MessageBox.Show(this, S.Success, Text, MessageBoxButtons.OK, MessageBoxIcon.Information);
            } catch (Exception ex) {
                // Make the next poll check the adapter afresh.
                seenPath = NotPolled;
                deviceOk = false;
                Say(() => string.Format(S.Failed, ex.Message), true);
                MessageBox.Show(this, string.Format(S.WriteFailed, ex.Message), Text, MessageBoxButtons.OK, MessageBoxIcon.Error);
            } finally {
                SetBusy(false);
            }
        }
        // Every 2 s, look for the adapter.  Polling only enumerates USB; the
        // adapter itself is spoken to (CHECK, read-only) once, when it
        // appears, so the bootloader is not sent a command every tick.
        // Writing is enabled only while an adapter that answered is present.
        protected override void OnShown(EventArgs e)
        {
            base.OnShown(e);
            if (fw == null) {
                return;
            }
            poll.Tick += OnPoll;
            poll.Start();
            OnPoll(null, EventArgs.Empty);
        }
        protected override void OnFormClosed(FormClosedEventArgs e)
        {
            poll.Dispose();
            base.OnFormClosed(e);
        }
        async void OnPoll(object sender, EventArgs e)
        {
            if (polling || busy) {
                return;
            }
            polling = true;
            try {
                var paths = await Task.Run(() => HidDevice.Find(Flasher.Vid, Flasher.Pid));
                string path = paths.Count > 0 ? paths[0] : null;
                if (path == seenPath || busy) {
                    return;                      // nothing changed
                }
                seenPath = path;
                deviceOk = false;
                writeButton.Enabled = false;
                if (path == null) {
                    SetDevice(() => S.NotConnected);
                    Say(() => S.PleaseConnect, true);
                    return;
                }
                SetDevice(() => S.Checking);
                Say(() => S.AdapterFound);
                byte[] v;
                try {
                    v = await Task.Run(() => ReadBootloaderVersion(path));
                } catch (Exception ex) {
                    SetDevice(() => S.NotResponding);
                    Say(() => string.Format(S.NoAnswer, ex.Message), true);
                    return;
                }
                deviceOk = true;
                SetDevice(() => string.Format(S.Connected, v[0], v[1], v[2]));
                Say(() => string.Format(S.ReadyToWrite, Firmware.DeclaredVersion[0],
                                        Firmware.DeclaredVersion[1], Firmware.DeclaredVersion[2]));
                writeButton.Enabled = true;
            } catch (Exception ex) {
                Say(() => string.Format(S.LookingFailed, ex.Message), true);
            } finally {
                polling = false;
            }
        }
        // CHECK: the version the bootloader recorded at the last START.
        // Read-only; the device is closed again.
        static byte[] ReadBootloaderVersion(string path)
        {
            using (var dev = HidDevice.Open(path)) {
                return new Flasher(dev).Check();
            }
        }
        // Runs on a worker thread; reports through the two Progress objects.
        static void Run(byte[] image, IProgress<int> progress, IProgress<Func<string>> say)
        {
            say.Report(() => S.LookingForAdapter);
            var paths = HidDevice.Find(Flasher.Vid, Flasher.Pid);
            if (paths.Count == 0) {
                throw new InvalidOperationException(S.NotFound);
            }
            using (var dev = HidDevice.Open(paths[0])) {
                var flasher = new Flasher(dev);
                byte[] v = flasher.Check();
                say.Report(() => string.Format(S.Preparing, v[0], v[1], v[2]));
                flasher.Start(Firmware.DeclaredVersion);
                say.Report(() => S.Writing);
                int last = -1;
                flasher.Write(image, (sent, total) => {
                    int pct = Math.Min(100, sent * 100 / total);
                    if (pct != last) {
                        last = pct;
                        progress.Report(pct);
                    }
                });
            }
        }
        void SetBusy(bool on)
        {
            busy = on;
            language.Enabled = !on;
            writeButton.Enabled = !on && deviceOk;
            UseWaitCursor = on;
        }
        protected override void OnFormClosing(FormClosingEventArgs e)
        {
            if (busy && e.CloseReason == CloseReason.UserClosing) {
                MessageBox.Show(this, S.PleaseWait, Text, MessageBoxButtons.OK, MessageBoxIcon.Warning);
                e.Cancel = true;
            }
            base.OnFormClosing(e);
        }
    }
}
