using Avalonia;
using Avalonia.Controls;
using Avalonia.Layout;
using Avalonia.Media;

namespace LightCurtainMonitor;

/// <summary>What to do now in large text, the Accept button, and every reach of the current set.</summary>
public sealed class PickPanel : Border
{
    private readonly TextBlock _title = new() { FontSize = 30, FontWeight = FontWeight.Bold,
        Foreground = Brushes.White, TextWrapping = TextWrapping.Wrap };
    private readonly TextBlock _advice = new() { FontSize = 15, Foreground = Brushes.White,
        TextWrapping = TextWrapping.Wrap, Margin = new Thickness(0, 6, 0, 0) };
    private readonly Border _banner;
    private readonly StackPanel _history = new() { Spacing = 4 };
    private readonly TextBlock _count = new() { FontSize = 12, FontWeight = FontWeight.SemiBold,
        Foreground = Paint("#687481"), Margin = new Thickness(0, 14, 0, 6) };
    private string _shown = "";

    public Button Accept { get; } = new() { Content = "Accept this reach", FontSize = 16, IsVisible = false,
        HorizontalAlignment = HorizontalAlignment.Stretch, HorizontalContentAlignment = HorizontalAlignment.Center,
        Padding = new Thickness(12, 10), Margin = new Thickness(0, 10, 0, 0) };
    public string Title => _title.Text ?? "";
    public int Rows => _history.Children.Count;

    public PickPanel()
    {
        Width = 330;
        Margin = new Thickness(16, 0, 0, 0);
        _banner = new Border { CornerRadius = new CornerRadius(6), Padding = new Thickness(16, 14), MinHeight = 130,
            Child = new StackPanel { Children = { _title, _advice } } };
        ToolTip.SetTip(Accept, "Count the last reach although the camera did not confirm it. Recorded as MANUAL.");
        var top = new StackPanel { Children = { _banner, Accept, _count } };
        DockPanel.SetDock(top, Dock.Top);
        Child = new DockPanel { Children = { top, new ScrollViewer { Content = _history } } };
    }

    public void Update(ShelfSnapshot state, bool cameraExpected)
    {
        var pick = state.Pick;
        var (color, title, advice) = Describe(state, cameraExpected);
        _banner.Background = Paint(color);
        _title.Text = title;
        _advice.Text = advice;
        Accept.IsVisible = pick?.CanAccept == true;

        var visits = pick?.Visits ?? [];
        string signature = string.Join("|", visits.Select(v => $"{v.Id}{v.Verdict}{v.Camera}{v.Final}{v.Note}"));
        if (signature == _shown) return;
        _shown = signature;
        _count.Text = visits.Length == 0 ? "" : "REACHES, NEWEST FIRST";
        _history.Children.Clear();
        foreach (var visit in visits.Reverse()) _history.Children.Add(Row(visit));
    }

    private static (string Color, string Title, string Advice) Describe(ShelfSnapshot state, bool cameraExpected)
    {
        const string gray = "#5B6670", blue = "#1D4ED8", green = "#16734B", red = "#B42318", amber = "#B45309";
        if (!state.BridgeConnected) return (gray, "Not connected", state.BridgeDetail);
        if (!state.X.Live || !state.Y.Live)
            return (red, "Light curtain fault", $"{(state.X.Live ? state.Y : state.X).Options.Name}: " +
                (state.X.Live ? state.Y : state.X).Detail);
        if (cameraExpected && state.Camera is not { Working: true })
            return (red, "Camera not ready", state.Camera?.Reason ?? "No result from the camera yet");
        if (state.Pick is not { } pick) return (gray, "Waiting", "No pick status yet");
        var last = pick.Visits.LastOrDefault();
        string cell = last is null ? "" : string.Join(" or ", last.Options);
        switch (pick.State)
        {
            case "OK": return (green, "Set complete", "Choose the next set and press Start.");
            case "ERROR": return (red, pick.Wrong.Length > 0
                ? (pick.Done.Contains(pick.Wrong[0]) ? "Already complete: " : "Wrong cell: ") + pick.Wrong[0]
                : "Error", pick.Wrong.Length > 0
                ? "Take your hand out and put back anything you took. Then pick the green cells." : pick.Detail);
            case "VERIFY": return (amber, pick.CanAccept ? $"Check {cell}" : "Cell uncertain",
                pick.CanAccept ? "The camera did not confirm this reach, so it was not counted. If the part was taken, press Accept."
                    : pick.Detail);
            case "PICKING":
                if (last is { Final: true, Verdict: "PICKING" }) return (blue, $"Checking {cell}", "Waiting for the camera.");
                if (last is { Final: false, Verdict: "PICKING" })
                    return (blue, cell.Length > 0 ? $"Hand in {cell}" : "Hand detected", "Take the part and withdraw your hand.");
                int left = pick.Progress?.Sum(p => p.Quantity - p.Picked) ?? pick.Expected.Length - pick.Done.Length;
                return (blue, "Pick the green cells", $"{left} planned pcs left." +
                    (pick.Detail.StartsWith("pick command rejected") ? $" {pick.Detail}" : ""));
            default: return (gray, "Ready", pick.Detail.StartsWith("pick command rejected") ? pick.Detail
                : "Choose a set and press Start.");
        }
    }

    private static Control Row(PickVisitView visit)
    {
        string color = visit.Verdict switch { "OK" => "#16734B", "ERROR" => "#B42318", "VERIFY" => "#B45309", _ => "#1D4ED8" };
        string camera = visit.Camera switch { "CONFIRMED" => "camera OK", "WITHHELD" => "camera did not confirm",
            "MANUAL" => "accepted by operator", "WAITING" when visit.Final => "waiting for camera", _ => "" };
        var row = new Grid { ColumnDefinitions = new("62,70,*") };
        Control[] parts = [
            new TextBlock { Text = visit.Options.Length == 1 ? visit.Options[0] : visit.Options.Length == 0 ? "—" : "?",
                FontSize = 14, FontWeight = FontWeight.Bold, Foreground = Paint("#18212B") },
            new TextBlock { Text = visit.Verdict, FontSize = 13, FontWeight = FontWeight.SemiBold, Foreground = Paint(color) },
            new TextBlock { Text = visit.Verdict == "ERROR" ? visit.Note : camera, FontSize = 12,
                Foreground = Paint("#687481"), TextWrapping = TextWrapping.Wrap }];
        for (int i = 0; i < parts.Length; i++) { Grid.SetColumn(parts[i], i); row.Children.Add(parts[i]); }
        ToolTip.SetTip(row, visit.Note);
        return row;
    }

    private static SolidColorBrush Paint(string color) => new(Color.Parse(color));
}
