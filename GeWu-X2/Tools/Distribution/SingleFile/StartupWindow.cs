using System;
using System.Drawing;
using System.Threading;
using System.Windows.Forms;

internal sealed class StartupProgress
{
    internal readonly int Stage;
    internal readonly string Detail;
    internal readonly int Percent;

    internal StartupProgress(int stage, string detail, int percent)
    { Stage = stage; Detail = detail; Percent = percent; }
}

/// <summary>The portable player's visible startup status; extraction stays on the worker thread.</summary>
internal sealed class StartupWindow : Form
{
    static readonly Color Surface = Color.FromArgb(239, 245, 255);
    static readonly Color Card = Color.FromArgb(225, 234, 248);
    static readonly Color Ink = Color.FromArgb(34, 52, 80);
    static readonly Color Muted = Color.FromArgb(87, 108, 140);
    static readonly Color Accent = Color.FromArgb(51, 119, 213);
    static readonly Color Border = Color.FromArgb(211, 223, 241);
    readonly CancellationTokenSource _cancellation = new CancellationTokenSource();
    readonly Label _headline;
    readonly Label _detail;
    readonly Label[] _steps = new Label[3];
    readonly ProgressBar _progress;
    readonly Button _cancel;
    readonly Font _headingFont;
    readonly Font _stepFont;
    readonly Font _activeFont;
    bool _completed;

    internal CancellationToken Cancellation { get { return _cancellation.Token; } }

    internal StartupWindow()
    {
        Text = BuildInfo.Title;
        ClientSize = new Size(640, 400);
        StartPosition = FormStartPosition.CenterScreen;
        FormBorderStyle = FormBorderStyle.FixedSingle;
        MaximizeBox = MinimizeBox = false;
        AutoScaleMode = AutoScaleMode.Dpi;
        BackColor = Surface;
        ForeColor = Ink;
        Font = new Font("Microsoft YaHei UI", 10F);
        _headingFont = new Font(Font.FontFamily, 23F, FontStyle.Bold);
        _stepFont = new Font(Font.FontFamily, 10F);
        _activeFont = new Font(Font.FontFamily, 10F, FontStyle.Bold);
        Icon = Icon.ExtractAssociatedIcon(Application.ExecutablePath);
        var brand = LabelAt("工训 · 机器人实践工作台", 32, 24, 576, 24);
        brand.ForeColor = Accent;
        brand.Font = _activeFont;
        _headline = LabelAt("正在准备护理任务仿真", 32, 62, 576, 50);
        _headline.Font = _headingFont;
        LabelAt("首次启动自动准备资源，之后直接使用本地缓存。", 34, 116, 570, 28).ForeColor = Muted;

        var steps = new TableLayoutPanel
        {
            Location = new Point(32, 169), Size = new Size(576, 66),
            ColumnCount = 3, RowCount = 1, BackColor = Card,
            Padding = new Padding(8, 0, 8, 0)
        };
        string[] captions = { "准备资源", "校验文件", "打开工作台" };
        for (int index = 0; index < _steps.Length; index++)
        {
            steps.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 100F / 3));
            _steps[index] = new Label
            {
                Dock = DockStyle.Fill, TextAlign = ContentAlignment.MiddleCenter,
                Text = (index + 1) + "  " + captions[index],
                ForeColor = Muted, Font = _stepFont, Margin = new Padding(4, 10, 4, 10)
            };
            steps.Controls.Add(_steps[index], index, 0);
        }
        Controls.Add(steps);
        _detail = LabelAt("正在准备启动…", 34, 252, 570, 34);
        _detail.ForeColor = Muted;
        _progress = new ProgressBar
        {
            Location = new Point(34, 291), Size = new Size(572, 8),
            Style = ProgressBarStyle.Marquee, MarqueeAnimationSpeed = 25
        };
        Controls.Add(_progress);
        LabelAt("准备完成后将打开仿真工作台。", 34, 326, 420, 46).ForeColor = Muted;
        _cancel = new Button
        {
            Text = "取消启动", Location = new Point(480, 327), Size = new Size(126, 44),
            FlatStyle = FlatStyle.Flat, BackColor = Card, ForeColor = Ink,
            Cursor = Cursors.Hand, TabIndex = 0
        };
        _cancel.FlatAppearance.BorderColor = Border;
        _cancel.FlatAppearance.MouseOverBackColor = Color.FromArgb(199, 218, 247);
        _cancel.Click += delegate { if (_completed) Close(); else CancelStartup(); };
        Controls.Add(_cancel);
        CancelButton = _cancel;
        FormClosing += delegate(object sender, FormClosingEventArgs closing)
        {
            if (_completed) return;
            closing.Cancel = true;
            CancelStartup();
        };
    }

    Label LabelAt(string text, int x, int y, int width, int height)
    {
        var label = new Label { Text = text, Location = new Point(x, y), Size = new Size(width, height) };
        Controls.Add(label);
        return label;
    }

    internal void UpdateProgress(StartupProgress status)
    {
        if (_completed || _cancellation.IsCancellationRequested) return;
        _detail.Text = status.Detail;
        for (int index = 0; index < _steps.Length; index++)
        {
            _steps[index].ForeColor = index <= status.Stage ? Accent : Muted;
            _steps[index].Font = index == status.Stage ? _activeFont : _stepFont;
            _steps[index].BackColor = index == status.Stage ? Color.FromArgb(199, 218, 247) : Card;
        }
        _progress.Style = status.Percent < 0 ? ProgressBarStyle.Marquee : ProgressBarStyle.Continuous;
        if (status.Percent >= 0) _progress.Value = Math.Max(0, Math.Min(100, status.Percent));
    }

    void CancelStartup()
    {
        _cancellation.Cancel();
        _cancel.Enabled = false;
        _detail.Text = "正在取消，等待当前文件操作结束…";
    }

    internal void Complete()
    {
        _completed = true;
        Close();
    }

    internal void ShowFailure(string message)
    {
        _completed = true;
        _headline.Text = "启动未完成";
        _detail.AutoSize = false;
        _detail.Height = 66;
        _detail.Text = message;
        _detail.ForeColor = Color.FromArgb(139, 53, 44);
        _progress.Visible = false;
        _cancel.Text = "关闭";
        _cancel.Enabled = true;
    }

    protected override void Dispose(bool disposing)
    {
        if (disposing)
        {
            _cancellation.Dispose();
            _headingFont.Dispose();
            _stepFont.Dispose();
            _activeFont.Dispose();
            if (Icon != null) Icon.Dispose();
            Font.Dispose();
        }
        base.Dispose(disposing);
    }
}
