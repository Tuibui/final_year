using Avalonia;
using Avalonia.Controls;
using Avalonia.Layout;
using Avalonia.Media;
using Avalonia.Threading;

namespace LightCurtainMonitor;

public sealed class MainWindow : Window
{
    private readonly MonitorOptions _options;
    private readonly RosbridgeClient _client;
    private readonly ShelfView _shelf = new();
    private readonly TextBlock _xStatus = StatusLabel("X: DISCONNECTED");
    private readonly TextBlock _yStatus = StatusLabel("Y: DISCONNECTED");
    private readonly TextBlock _camera = StatusLabel("Camera: —");
    private readonly PickPanel _panel = new();
    private readonly SensorPanel _sensors = new() { IsVisible = false };
    private readonly TimingPanel _timing = new() { IsVisible = false };
    private string? _timingError;
    private readonly TextBlock _bridge = StatusLabel("ROSbridge: connecting");
    private readonly TextBlock _cells = StatusLabel("Cells: —");
    private readonly TextBox _endpoint = new() { Watermark = "ws://localhost:9090", MinWidth = 180, FontSize = 12 };
    private readonly Button _connect = new() { Content = "Reconnect", FontSize = 12 };
    private readonly Button _mode = new() { Content = "Mode: CELLS", FontSize = 12 };
    private readonly Button _resetLatency = new() { Content = "Reset", FontSize = 12, IsVisible = false };
    private readonly LatencyPanel _latency = new();
    private readonly ComboBox _pickSetNumber = new()
    {
        ItemsSource = new[] { "Manual" }.Concat(Enumerable.Range(1, 11).Select(i => $"Set {i:00}")).ToArray(),
        SelectedIndex = 1, MinWidth = 100, FontSize = 12
    };
    private readonly TextBox _pickList = new() { Watermark = "R1C1, R1C3, R2C3", MinWidth = 190, FontSize = 12, IsVisible = false };
    private readonly Button _pickSet = new() { Content = "Start", FontSize = 12 };
    private readonly Button _pickFinish = new() { Content = "Finish", FontSize = 12 };
    private readonly Button _pickClear = new() { Content = "Clear", FontSize = 12 };
    private readonly Border _pickBadge = new() { CornerRadius = new CornerRadius(4), Padding = new Thickness(10, 3) };
    private readonly TextBlock _pickState = new() { Text = "PICK: —", FontSize = 14, FontWeight = FontWeight.Bold,
        Foreground = Brushes.White };
    private readonly TextBlock _pickDetail = new() { FontSize = 11, VerticalAlignment = VerticalAlignment.Center,
        TextTrimming = TextTrimming.CharacterEllipsis };
    private readonly Grid _pickBar;
    private readonly Viewbox _shelfBox, _latencyBox;
    private ViewMode _viewMode = ViewMode.Cells;

    public enum ViewMode { Cells, Sensors, Timing, Beams, Latency }
    private readonly DispatcherTimer _timer;
    private CancellationTokenSource? _cancellation;
    private Task? _connectionTask;
    private int _demoStep;
    private bool _closed;

    public MainWindow(MonitorOptions options, bool startServices = true)
    {
        _options = options;
        _client = new(options);
        Title = options.Demo ? "Pick monitor / DEMO" : "Pick monitor";
        Width = 1240;
        Height = 820;
        MinWidth = 900;
        MinHeight = 650;
        Background = Brushes.White;
        _endpoint.Text = options.Endpoint;
        _shelf.Rows = options.Rows;
        _shelf.Cols = options.Cols;
        _endpoint.IsEnabled = !options.Demo;
        _connect.IsEnabled = !options.Demo;

        var root = new Grid { RowDefinitions = new("Auto,Auto,*"), ColumnDefinitions = new("*,Auto"), Margin = new Thickness(16, 12) };
        _pickBadge.Child = _pickState;
        _pickBar = new Grid { ColumnDefinitions = new("Auto,Auto,Auto,Auto,Auto,Auto,*"), ColumnSpacing = 10,
            Margin = new Thickness(0, 0, 0, 6) };
        Control[] pickControls = [_pickSetNumber, _pickList, _pickSet, _pickFinish, _pickClear, _pickBadge, _pickDetail];
        for (int column = 0; column < pickControls.Length; column++)
        {
            Grid.SetColumn(pickControls[column], column);
            _pickBar.Children.Add(pickControls[column]);
        }
        ToolTip.SetTip(_pickBadge, "PICKING: planned reaches remain\nOK: all planned reaches complete\n" +
            "ERROR: wrong cell, extra reach, multiple hands or shortage at Finish\nVERIFY: cell is uncertain; no quantity credited");
        ToolTip.SetTip(_pickFinish, "Check the set for missing planned reaches");
        _pickSetNumber.SelectionChanged += (_, _) => _pickList.IsVisible = _pickSetNumber.SelectedIndex == 0;
        _pickSet.Click += async (_, _) => await _client.SetPickListAsync(_pickSetNumber.SelectedIndex > 0
            ? $"SET {_pickSetNumber.SelectedIndex:00}" : _pickList.Text ?? "");
        _pickFinish.Click += async (_, _) => await _client.SetPickListAsync("FINISH");
        _pickClear.Click += async (_, _) => { _pickList.Text = ""; await _client.SetPickListAsync(""); };
        _panel.Accept.Click += async (_, _) => await _client.SetPickListAsync("ACCEPT");
        Grid.SetRow(_panel, 2);
        Grid.SetColumn(_panel, 1);
        root.Children.Add(_panel);
        Grid.SetRow(_sensors, 2);
        Grid.SetColumnSpan(_sensors, 2);
        root.Children.Add(_sensors);
        Grid.SetRow(_timing, 2);
        Grid.SetColumnSpan(_timing, 2);
        root.Children.Add(_timing);
        _timing.Start.Click += (_, _) => RecordTiming(true);
        _timing.Stop.Click += (_, _) => RecordTiming(false);
        Grid.SetColumnSpan(_pickBar, 2);
        Grid.SetRow(_pickBar, 1);
        root.Children.Add(_pickBar);
        var toolbar = new Grid { ColumnDefinitions = new("Auto,Auto,Auto,Auto,Auto,*,Auto,Auto,Auto"),
            ColumnSpacing = 16, Margin = new Thickness(0, 0, 0, 8) };
        Control[] controls = [_xStatus, _yStatus, _camera, _cells, _bridge, _endpoint, _mode, _resetLatency, _connect];
        ToolTip.SetTip(_mode, "CELLS: one hand per pick (multiple hands = ERROR)\n" +
            "SENSORS: live values of the curtains and the camera, separately\n" +
            "TIMING: from the first image of the reaching hand to the confirmation, with recording\n" +
            "BEAMS: raw beams only\nLATENCY: timing of each curtain and GL-V minus GL-R per hand (latency_probe)");
        ToolTip.SetTip(_resetLatency, "Clear latency statistics and start new CSV files");
        _mode.Click += (_, _) => SetMode(_viewMode switch
        {
            ViewMode.Cells => ViewMode.Sensors,
            ViewMode.Sensors => ViewMode.Timing,
            ViewMode.Timing => ViewMode.Beams,
            ViewMode.Beams => ViewMode.Latency,
            _ => ViewMode.Cells,
        });
        _resetLatency.Click += async (_, _) => { _latency.Clear(); await _client.ResetLatencyAsync(); };
        for (int column = 0; column < controls.Length; column++)
        {
            Grid.SetColumn(controls[column], column);
            toolbar.Children.Add(controls[column]);
        }
        Grid.SetColumnSpan(toolbar, 2);
        root.Children.Add(toolbar);
        _shelfBox = new Viewbox { Child = _shelf, Stretch = Stretch.Uniform,
            HorizontalAlignment = HorizontalAlignment.Center, VerticalAlignment = VerticalAlignment.Center };
        _latencyBox = new Viewbox { Child = _latency, Stretch = Stretch.Uniform, IsVisible = false,
            HorizontalAlignment = HorizontalAlignment.Center, VerticalAlignment = VerticalAlignment.Center };
        foreach (var box in new[] { _shelfBox, _latencyBox })
        {
            Grid.SetRow(box, 2);
            root.Children.Add(box);
        }
        Content = root;

        _timer = new DispatcherTimer { Interval = TimeSpan.FromMilliseconds(100) };
        _timer.Tick += (_, _) =>
        {
            if (_options.Demo) _client.UpdateDemo(_options.DemoBoth, _demoStep++ / 5);
            RenderSnapshot(_client.Snapshot());
        };
        _connect.Click += async (_, _) => await RestartConnectionAsync();
        Opened += async (_, _) =>
        {
            if (!startServices) return;
            _timer.Start();
            if (!options.Demo) await RestartConnectionAsync();
        };
        Closed += (_, _) =>
        {
            _closed = true;
            try { _client.Timing.Stop(); } catch (IOException) { }
            _timer.Stop();
            _cancellation?.Cancel();
        };
        RenderSnapshot(_client.Snapshot());
    }

    private async Task RestartConnectionAsync()
    {
        string endpoint = _endpoint.Text?.Trim() ?? "";
        try { MonitorOptions.ValidateEndpoint(endpoint); }
        catch (ArgumentException error)
        {
            _bridge.Text = "ROSbridge: invalid URL";
            _bridge.Foreground = Brush("#B42318");
            ToolTip.SetTip(_bridge, error.Message);
            return;
        }
        _connect.IsEnabled = false;
        try
        {
            if (_cancellation != null) await _cancellation.CancelAsync();
            if (_connectionTask != null) await _connectionTask;
            _cancellation?.Dispose();
            if (_closed) return;
            _cancellation = new();
            _client.Reset("Connecting...");
            _connectionTask = _client.RunAsync(endpoint, _cancellation.Token);
        }
        finally { if (!_closed) _connect.IsEnabled = true; }
    }

    /// <summary>Recording goes on while another page is shown, so a set can be picked meanwhile.</summary>
    public void RecordTiming(bool on)
    {
        try
        {
            _timingError = null;
            if (on) _client.Timing.Start(_options.LogDirectory);
            else _client.Timing.Stop();
        }
        catch (Exception error) when (error is IOException or UnauthorizedAccessException)
        {
            _timingError = $"Cannot save: {error.Message}";
        }
        ShowMode();
        _timing.Update(_client.Timing, _timingError);
    }

    private void ShowMode() => _mode.Content = $"Mode: {_viewMode.ToString().ToUpperInvariant()}{(_client.Timing.Recording ? " · REC" : "")}";

    public void SetMode(ViewMode mode)
    {
        _viewMode = mode;
        _shelf.CellMode = mode == ViewMode.Cells;
        _shelfBox.IsVisible = mode is ViewMode.Cells or ViewMode.Beams;
        _sensors.IsVisible = mode == ViewMode.Sensors;
        _timing.IsVisible = mode == ViewMode.Timing;
        _latencyBox.IsVisible = _resetLatency.IsVisible = mode == ViewMode.Latency;
        _pickBar.IsVisible = _panel.IsVisible = mode == ViewMode.Cells;
        ShowMode();
        RenderSnapshot(_client.Snapshot());
    }

    public TimingRecorder Timing => _client.Timing;

    public void RenderSnapshot(ShelfSnapshot state)
    {
        _shelf.Update(state);
        _latency.Update(state);
        _sensors.Update(state);
        if (_timing.IsVisible) _timing.Update(_client.Timing, _timingError);
        UpdateAxisStatus(_xStatus, "X", state.X);
        UpdateAxisStatus(_yStatus, "Y", state.Y);
        if (state.Y.Ossd is bool yOssd) _yStatus.Text += yOssd ? " · OSSD ON" : " · OSSD OFF";
        if (state.X.Ossd is bool xOssd) _xStatus.Text += xOssd ? " · OSSD ON" : " · OSSD OFF";
        _bridge.Text = state.Demo ? "ROSbridge: DEMO" : state.BridgeConnected ? "ROSbridge: connected" : "ROSbridge: disconnected";
        _bridge.Foreground = Brush(state.Demo ? "#92400E" : state.BridgeConnected ? "#16734B" : "#B42318");
        ToolTip.SetTip(_bridge, state.BridgeDetail);
        _cells.IsVisible = _shelf.CellMode;
        RenderPick(state.Pick);
        _camera.IsVisible = _options.CameraTopic.Length > 0;
        bool cameraOk = state.Camera is { Working: true };
        _camera.Text = !cameraOk ? "Camera: NO RESULT" : state.Camera!.Hands == 0 || !state.Camera.Steady ? "Camera: LIVE"
            : $"Camera: LIVE · hand = {state.Camera.Hands}";
        _camera.Foreground = Brush(cameraOk ? "#16734B" : "#B42318");
        ToolTip.SetTip(_camera, state.Camera is { } c ? $"Result age {c.AgeMs:0} ms, {c.Reason}" : "No recent camera message");
        _panel.Update(state, _options.CameraTopic.Length > 0 && !state.Demo);
        if (state.Hands is { } hands)
        {
            _cells.Text = hands.Summary();
            _cells.Foreground = Brush(!hands.Valid || hands.MultipleHands ? "#B42318" : hands.Ambiguous ? "#92400E" : "#18212B");
            ToolTip.SetTip(_cells, $"{hands.Detail}\nGL-V minus GL-R delay: {hands.DelayMs:0} ms");
        }
        else
        {
            _cells.Text = "Cells: no mapper";
            _cells.Foreground = Brush("#687481");
            ToolTip.SetTip(_cells, $"No recent {_options.HandsTopic} message (shelf_mapper not running?)");
        }
    }

    private void RenderPick(PickView? pick)
    {
        string state = pick?.State ?? "—";
        _pickState.Text = $"PICK: {state}";
        _pickBadge.Background = Brush(state switch
        {
            "OK" => "#16734B", "PICKING" => "#1D4ED8", "ERROR" => "#B42318",
            "VERIFY" => "#B45309", _ => "#8C969F",
        });
        if (pick is null)
        {
            _pickDetail.Text = $"No {_options.PickStatusTopic} (shelf_mapper not running?)";
            return;
        }
        string progress = pick.Progress is { Length: > 0 } quantities
            ? $"{(pick.SetNumber > 0 ? $"Set {pick.SetNumber:00} · " : "")}{quantities.Sum(p => p.Picked)}/{quantities.Sum(p => p.Quantity)} planned pcs · {quantities.Sum(p => p.ReachesDone)}/{quantities.Sum(p => p.Reaches)} reaches · "
            : pick.Expected.Length > 0 ? $"{pick.Done.Length}/{pick.Expected.Length} picked · " : "";
        _pickDetail.Text = progress + pick.Detail;
        ToolTip.SetTip(_pickDetail, string.Join("\n", pick.Visits.Reverse().Take(12).Select(v =>
            $"{v.Verdict,-6} {string.Join(" or ", v.Options)}{(v.Final ? "" : " (open)")}: {v.Note}")));
    }

    private static void UpdateAxisStatus(TextBlock label, string name, AxisView axis)
    {
        label.Text = $"{name} {axis.Options.Name}: {axis.Health.ToString().ToUpperInvariant()}";
        label.Foreground = Brush(axis.Live ? "#16734B" : axis.Health == AxisHealth.Fault ? "#92400E" : "#B42318");
        ToolTip.SetTip(label, axis.Detail);
    }

    private static TextBlock StatusLabel(string text) => new()
    {
        Text = text, FontSize = 11, FontWeight = FontWeight.SemiBold,
        VerticalAlignment = VerticalAlignment.Center
    };

    private static SolidColorBrush Brush(string color) => new(Color.Parse(color));
}
