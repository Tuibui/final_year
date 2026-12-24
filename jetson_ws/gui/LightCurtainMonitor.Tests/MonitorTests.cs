using System.Net;
using System.Net.Sockets;
using System.Net.WebSockets;
using System.Text.Json;
using Avalonia;
using Avalonia.Headless;
using Avalonia.Headless.XUnit;
using Xunit;

[assembly: AvaloniaTestApplication(typeof(LightCurtainMonitor.Tests.TestAppBuilder))]

namespace LightCurtainMonitor.Tests;

public static class TestAppBuilder
{
    public static AppBuilder BuildAvaloniaApp() => AppBuilder.Configure<App>()
        .UseHeadless(new AvaloniaHeadlessPlatformOptions { UseHeadlessDrawing = false })
        .UseSkia().WithInterFont();
}

public sealed class MonitorTests
{
    private static AxisFrame Frame(int blockedIndex, long stamp = 1_000_000_000, double received = 100,
        int count = 52, bool ossd = false) => new(
        Enumerable.Range(0, count).Select(i => new BeamReading(i == blockedIndex, 0)).ToArray(), stamp, received, ossd);

    private static AxisView View(AxisOptions options, AxisFrame? frame, double now = 100) =>
        AxisView.Create(options, frame, null, true, now, 1000);

    [Fact]
    public void SwappedAxesKeepRawBeamIdentityAndReverseTheVerticalBars()
    {
        var options = new MonitorOptions();
        options.Validate();
        Assert.Equal(51, options.X.DisplayIndex(0));
        Assert.Equal(0, options.X.DisplayIndex(51));
        Assert.Equal(0, options.Y.DisplayIndex(0));
        Assert.Equal(39, options.Y.DisplayIndex(39));
        Assert.Throws<ArgumentOutOfRangeException>(() => options.Y.DisplayIndex(40));
        Assert.Throws<ArgumentOutOfRangeException>(() => options.X.DisplayIndex(52));
        var x = View(options.X, Frame(15));
        Assert.True(x.BeamState(15));
        Assert.False(x.BeamState(14));
    }

    [Fact]
    public void MissingOrStaleAxisIsUnknownForEveryBeam()
    {
        var options = new MonitorOptions();
        var missing = View(options.Y, null);
        Assert.Equal(AxisHealth.Disconnected, missing.Health);
        Assert.All(Enumerable.Range(0, 40), i => Assert.Null(missing.BeamState(i)));
        var stale = View(options.Y, Frame(30, count: 40), now: 102);
        Assert.Equal(AxisHealth.Stale, stale.Health);
        Assert.All(Enumerable.Range(0, 40), i => Assert.Null(stale.BeamState(i)));
        Assert.Null(stale.Ossd);
    }

    [Fact]
    public void GlvAxisShowsMeasuredOssdAndGlrDoesNot()
    {
        var options = new MonitorOptions();
        options.Validate();
        Assert.Equal("GL-V", options.Y.Name);
        Assert.Equal("/gl_v/status", options.Y.Topic);
        Assert.False(View(options.Y, Frame(5, count: 40, ossd: false)).Ossd);
        Assert.True(View(options.Y, Frame(-1, count: 40, ossd: true)).Ossd);
        Assert.Null(View(options.X, Frame(5, ossd: true)).Ossd);
    }

    [Fact]
    public void FaultAndBridgeLossDoNotAppearClear()
    {
        var options = new MonitorOptions();
        var frame = Frame(15);
        frame.Beams[0] = new(false, 2);
        var fault = View(options.X, frame);
        Assert.Equal(AxisHealth.Fault, fault.Health);
        Assert.False(fault.Live);
        var offline = AxisView.Create(options.X, Frame(15), null, false, 100, 1000);
        Assert.Null(offline.Frame);
        Assert.Null(offline.BeamState(15));
        Assert.Null(fault.BeamState(0));
        Assert.True(fault.BeamState(15));
    }

    private static object Message(bool duplicate = false, int count = 52, bool ossd = false) => new
    {
        header = new { stamp = new { sec = 1, nanosec = 0 } }, beam_count = count, ossd_a = ossd,
        beams = Enumerable.Range(0, count).Select(i => new { index = duplicate && i == count - 1 ? 0 : i,
            blocked = i == 15, health = 0 }).ToArray()
    };

    private static object Hands(bool ambiguous = false, bool multipleHands = false) => new
    {
        header = new { stamp = new { sec = 1, nanosec = 0 } }, valid = true, ambiguous,
        multiple_hands = multipleHands,
        hand_count = ambiguous || multipleHands ? 0 : 2, detail = "test", y_minus_x_delay_s = 0.03,
        hands = ambiguous || multipleHands ? Array.Empty<object>() : new object[]
        {
            new { hand_id = 1, row = 1, col = 5, x_first = 1, x_last = 2, y_first = 1, y_last = 2 },
            new { hand_id = 2, row = 5, col = 1, x_first = 1, x_last = 2, y_first = 1, y_last = 2 },
        },
        candidates = !ambiguous ? Array.Empty<object>() : new object[]
        {
            new { hand_id = 0, row = 1, col = 1, x_first = 0, x_last = 0, y_first = 0, y_last = 0 },
            new { hand_id = 0, row = 1, col = 5, x_first = 0, x_last = 0, y_first = 0, y_last = 0 },
            new { hand_id = 0, row = 5, col = 1, x_first = 0, x_last = 0, y_first = 0, y_last = 0 },
            new { hand_id = 0, row = 5, col = 5, x_first = 0, x_last = 0, y_first = 0, y_last = 0 },
        },
    };

    [Fact]
    public void PickStatusIsParsed()
    {
        var pick = PickView.Parse(JsonSerializer.SerializeToElement(Pick()), 100);
        Assert.Equal("ERROR", pick.State);
        Assert.Equal(new[] { "R1C1", "R1C3", "R2C3" }, pick.Expected);
        Assert.Equal(2, pick.Visits[1].Options.Length);
        Assert.Equal((2, 3), PickView.Cell("R2C3"));
        Assert.Null(PickView.Cell("R2C3(outside)"));
    }

    private static object QuantityPick() => new
    {
        state = "PICKING", set_number = 1, finish_requested = false,
        expected = new[] { "R1C3", "R2C4", "R4C4", "R5C4" },
        done = new[] { "R2C4" }, wrong = Array.Empty<string>(), doubt = Array.Empty<string>(),
        visits = Array.Empty<object>(), detail = "Set 01",
        progress = new[]
        {
            new { cell = "R1C3", quantity = 1, picked = 0, per_reach = 1, next_quantity = 1, reaches = 1, reaches_done = 0 },
            new { cell = "R2C4", quantity = 4, picked = 4, per_reach = 4, next_quantity = 0, reaches = 1, reaches_done = 1 },
            new { cell = "R4C4", quantity = 4, picked = 1, per_reach = 1, next_quantity = 1, reaches = 4, reaches_done = 1 },
            new { cell = "R5C4", quantity = 3, picked = 0, per_reach = 3, next_quantity = 3, reaches = 1, reaches_done = 0 },
        }
    };

    [Fact]
    public void QuantityPickProgressIsParsed()
    {
        var pick = PickView.Parse(JsonSerializer.SerializeToElement(QuantityPick()), 100);
        Assert.Equal(1, pick.SetNumber);
        Assert.Equal("PICKING", pick.State);
        Assert.Equal(1, pick.Progress![0].NextQuantity);
        Assert.Equal(1, pick.Progress[0].Reaches);
        Assert.Equal(4, pick.Progress[2].Reaches);
        Assert.Equal(0, pick.Progress[1].NextQuantity);
        Assert.Equal(3, pick.Progress[3].NextQuantity);
        Assert.Contains("R2C4", pick.Done);
    }

    private static object Pick() => new
    {
        state = "ERROR",
        expected = new[] { "R1C1", "R1C3", "R2C3" },
        done = new[] { "R1C1" },
        wrong = Array.Empty<string>(),
        doubt = new[] { "R1C2", "R1C3", "R2C2", "R2C3" },
        visits = new object[]
        {
            new { visit_id = 1, verdict = "OK", final = true, options = new[] { "R1C1" }, note = "in the pick list" },
            new { visit_id = 2, verdict = "ERROR", final = false, options = new[] { "R1C2+R2C3", "R1C3+R2C2" },
                note = "every possibility includes a cell outside the pick list" },
        },
        detail = "R1C2+R2C3 or R1C3+R2C2: every possibility includes a cell outside the pick list",
    };

    [Fact]
    public void ShelfHandsAreParsedAndSummarized()
    {
        var hands = HandsView.Parse(JsonSerializer.SerializeToElement(Hands()), 100);
        Assert.Equal("Cells: R1C5, R5C1", hands.Summary());
        Assert.Equal(30, hands.DelayMs, 3);
        var ambiguous = HandsView.Parse(JsonSerializer.SerializeToElement(Hands(ambiguous: true)), 100);
        Assert.Equal("Cells: AMBIGUOUS (4 candidates)", ambiguous.Summary());
        var error = HandsView.Parse(JsonSerializer.SerializeToElement(Hands(multipleHands: true)), 100);
        Assert.True(error.MultipleHands);
        Assert.Equal("Cells: ERROR — multiple hands", error.Summary());
        var config = new MonitorOptions { HandsTopic = "/gl_r/status" };
        Assert.Throws<ArgumentException>(config.Validate);
    }

    [Fact]
    public void MalformedDataAndInvalidConfigurationAreRejected()
    {
        var duplicate = JsonSerializer.SerializeToElement(Message(duplicate: true));
        Assert.Throws<FormatException>(() => CurtainData.Parse(duplicate, 52, 100));
        var valid = JsonSerializer.SerializeToElement(Message());
        Assert.Throws<FormatException>(() => CurtainData.Parse(valid, 64, 100));
        Assert.True(CurtainData.Parse(valid, 52, 100).Beams[15].Blocked);
        var glv = JsonSerializer.SerializeToElement(Message(count: 40, ossd: true));
        Assert.True(CurtainData.Parse(glv, 40, 100).Ossd);
        var config = new MonitorOptions();
        config.Y.Topic = config.X.Topic;
        Assert.Throws<ArgumentException>(config.Validate);
        config = new();
        config.X.BeamCount = 0;
        Assert.Throws<ArgumentException>(config.Validate);
        config = new();
        config.Y.Port = "C";
        Assert.Throws<ArgumentException>(config.Validate);
    }

    [Fact]
    public async Task WebSocketSubscriptionsFragmentedFramesAndDisconnectAreHandled()
    {
        var portProbe = new TcpListener(IPAddress.Loopback, 0);
        portProbe.Start();
        int port = ((IPEndPoint)portProbe.LocalEndpoint).Port;
        portProbe.Stop();
        using var server = new HttpListener();
        server.Prefixes.Add($"http://127.0.0.1:{port}/");
        server.Start();
        using var cancellation = new CancellationTokenSource(TimeSpan.FromSeconds(10));
        var client = new RosbridgeClient(new MonitorOptions());
        var running = client.RunAsync($"ws://127.0.0.1:{port}/", cancellation.Token);
        try
        {
            var context = await server.GetContextAsync().WaitAsync(cancellation.Token);
            using var socket = (await context.AcceptWebSocketAsync(null)).WebSocket;
            var buffer = new byte[4096];
            var topics = new List<string>();
            for (int i = 0; i < 7; i++)
            {
                var response = await socket.ReceiveAsync(new ArraySegment<byte>(buffer), cancellation.Token);
                using var subscription = JsonDocument.Parse(buffer.AsMemory(0, response.Count));
                Assert.Equal("subscribe", subscription.RootElement.GetProperty("op").GetString());
                topics.Add(subscription.RootElement.GetProperty("topic").GetString()!);
            }
            Assert.Equal(new[] { "/gl_r/status", "/gl_v/status", "/shelf/hands", "/latency/stats", "/shelf/pick_status",
                "/deepstream/detections", "/fusion/pick_timing" }, topics);
            byte[] latencyBytes = JsonSerializer.SerializeToUtf8Bytes(new { op = "publish", topic = "/latency/stats",
                msg = new { entry_count = 3, entry_median_ms = 104.5, csv_path = "/tmp/a.csv", detail = "ok" } });
            await socket.SendAsync(new ArraySegment<byte>(latencyBytes), WebSocketMessageType.Text, true, cancellation.Token);
            await WaitUntil(() => client.Snapshot().Latency != null, cancellation.Token);
            Assert.Equal(104.5, client.Snapshot().Latency!["entry_median_ms"]);
            Assert.Equal("/tmp/a.csv", client.Snapshot().Latency!.CsvPath);
            await client.ResetLatencyAsync();
            foreach (string expected in new[] { "advertise", "publish" })
            {
                var response = await socket.ReceiveAsync(new ArraySegment<byte>(buffer), cancellation.Token);
                using var packet = JsonDocument.Parse(buffer.AsMemory(0, response.Count));
                Assert.Equal(expected, packet.RootElement.GetProperty("op").GetString());
                Assert.Equal("/latency/reset", packet.RootElement.GetProperty("topic").GetString());
            }
            byte[] handsBytes = JsonSerializer.SerializeToUtf8Bytes(new { op = "publish", topic = "/shelf/hands", msg = Hands() });
            await socket.SendAsync(new ArraySegment<byte>(handsBytes), WebSocketMessageType.Text, true, cancellation.Token);
            await WaitUntil(() => client.Snapshot().Hands != null, cancellation.Token);
            Assert.Equal("Cells: R1C5, R5C1", client.Snapshot().Hands!.Summary());
            byte[] bytes = JsonSerializer.SerializeToUtf8Bytes(new { op = "publish", topic = "/gl_r/status", msg = Message() });
            await socket.SendAsync(new ArraySegment<byte>(bytes, 0, 100), WebSocketMessageType.Text, false, cancellation.Token);
            await socket.SendAsync(new ArraySegment<byte>(bytes, 100, bytes.Length - 100), WebSocketMessageType.Text, true, cancellation.Token);
            await WaitUntil(() => client.Snapshot().X.Live, cancellation.Token);
            Assert.Equal(1, client.Snapshot().X.Blocked);
            Assert.Equal(AxisHealth.Disconnected, client.Snapshot().Y.Health);
            Assert.Null(client.Snapshot().Y.BeamState(15));
            await socket.CloseOutputAsync(WebSocketCloseStatus.NormalClosure, "test complete", cancellation.Token);
            await WaitUntil(() => !client.Snapshot().BridgeConnected, cancellation.Token);
            Assert.Null(client.Snapshot().X.Frame);
        }
        finally
        {
            await cancellation.CancelAsync();
            await running;
            server.Stop();
        }
    }

    private static async Task WaitUntil(Func<bool> ready, CancellationToken token)
    {
        while (!ready()) await Task.Delay(10, token);
    }

    [AvaloniaFact]
    public void RenderDebugScreensWithoutHardware()
    {
        var options = new MonitorOptions { Demo = true };
        var client = new RosbridgeClient(options);
        var window = new MainWindow(options, startServices: false);
        window.Show();
        string directory = Environment.GetEnvironmentVariable("MONITOR_SCREENSHOT_DIR")
            ?? Path.GetFullPath("../../../../../../runtime/gui-validation", AppContext.BaseDirectory);
        Directory.CreateDirectory(directory);
        try
        {
            client.UpdateDemo(both: false, step: 0);
            window.RenderSnapshot(client.Snapshot());
            using (var screenshot = window.CaptureRenderedFrame())
            {
                Assert.NotNull(screenshot);
                screenshot.Save(Path.Combine(directory, "x-live-y-disconnected.png"));
            }
            client.UpdateDemo(both: true, step: 0);
            window.RenderSnapshot(client.Snapshot());
            using (var screenshot = window.CaptureRenderedFrame())
            {
                Assert.NotNull(screenshot);
                screenshot.Save(Path.Combine(directory, "both-axes-raw-beams.png"));
            }
            var ambiguous = HandsView.Parse(JsonSerializer.SerializeToElement(Hands(ambiguous: true)), CurtainData.Now);
            window.RenderSnapshot(client.Snapshot() with { Hands = ambiguous });
            using (var screenshot = window.CaptureRenderedFrame())
            {
                Assert.NotNull(screenshot);
                screenshot.Save(Path.Combine(directory, "two-hands-ambiguous.png"));
            }
            window.SetMode(MainWindow.ViewMode.Latency);
            for (int step = 0; step < 300; step += 10)
            {
                client.UpdateDemo(both: true, step);
                window.RenderSnapshot(client.Snapshot());
            }
            using (var screenshot = window.CaptureRenderedFrame())
            {
                Assert.NotNull(screenshot);
                screenshot.Save(Path.Combine(directory, "latency-mode.png"));
            }
            // User example: list R1C1, R1C3, R2C3; hands in R1C2 (wrong) + R2C3 entered together.
            window.SetMode(MainWindow.ViewMode.Cells);
            var crossed = new HandsView(true, true, [],
                [new(0, 1, 2), new(0, 1, 3), new(0, 2, 2), new(0, 2, 3)], "two hands crossed", 57, CurtainData.Now);
            var pick = PickView.Parse(JsonSerializer.SerializeToElement(Pick()), CurtainData.Now);
            window.RenderSnapshot(client.Snapshot() with { Hands = crossed, Pick = pick });
            using (var screenshot = window.CaptureRenderedFrame())
            {
                Assert.NotNull(screenshot);
                screenshot.Save(Path.Combine(directory, "pick-crossing-error.png"));
            }
            var quantityPick = PickView.Parse(JsonSerializer.SerializeToElement(QuantityPick()), CurtainData.Now);
            var clearHands = new HandsView(true, false, [], [], "0 hands", 57, CurtainData.Now);
            window.RenderSnapshot(client.Snapshot() with { Hands = clearHands, Pick = quantityPick });
            using (var screenshot = window.CaptureRenderedFrame())
            {
                Assert.NotNull(screenshot);
                screenshot.Save(Path.Combine(directory, "pick-quantity-progress.png"));
            }
        }
        finally { window.Close(); }
    }

    private static ShelfSnapshot Picking(string state, params PickVisitView[] visits)
    {
        var options = new MonitorOptions();
        return new(View(options.X, Frame(-1)), View(options.Y, Frame(-1, count: 40)), true, "", false,
            Pick: new(state, ["R1C1", "R2C3"], ["R1C1"], [], [], visits, "detail", 100,
                [new("R1C1", 1, 1, 1, 0, 1, 1), new("R2C3", 2, 1, 1, 1, 2, 1)], 1),
            Camera: new(true, 1, 270, "", 100));
    }

    [Fact]
    public void CameraFieldsAreParsedAndOldMessagesStillWork()
    {
        using var json = JsonDocument.Parse("""
            {"state":"VERIFY","expected":["R2C3"],"done":[],"wrong":[],"doubt":[],"detail":"",
             "visits":[{"visit_id":4,"verdict":"VERIFY","final":true,"options":["R2C3"],"note":"n","camera":"WITHHELD"}]}
            """);
        var pick = PickView.Parse(json.RootElement, 1);
        Assert.Equal("WITHHELD", pick.Visits[0].Camera);
        Assert.True(pick.CanAccept);
        using var old = JsonDocument.Parse("""
            {"state":"VERIFY","expected":[],"done":[],"wrong":[],"doubt":[],"detail":"",
             "visits":[{"verdict":"VERIFY","final":true,"options":["R2C3"],"note":""}]}
            """);
        Assert.False(PickView.Parse(old.RootElement, 1).CanAccept);
        using var camera = JsonDocument.Parse("""{"status":"UNKNOWN","hand_count":0,"pipeline_age_ms":-1,"reason":"stream_stale"}""");
        Assert.False(CameraView.Parse(camera.RootElement, 1).Working);
    }

    [AvaloniaFact]
    public void PanelSaysWhatToDoAndOffersAcceptOnlyWhenTheCameraWithheld()
    {
        var panel = new PickPanel();
        panel.Update(Picking("PICKING", new PickVisitView("OK", true, ["R1C1"], "", 1, "CONFIRMED")), true);
        Assert.Equal("Pick the green cells", panel.Title);
        Assert.False(panel.Accept.IsVisible);
        panel.Update(Picking("VERIFY", new PickVisitView("OK", true, ["R1C1"], "", 1, "CONFIRMED"),
            new PickVisitView("VERIFY", true, ["R2C3"], "", 2, "WITHHELD")), true);
        Assert.Equal("Check R2C3", panel.Title);
        Assert.True(panel.Accept.IsVisible);
        Assert.Equal(2, panel.Rows);
        panel.Update(Picking("OK") with { Camera = null }, true);
        Assert.Equal("Camera not ready", panel.Title);
    }

    [AvaloniaFact]
    public void SensorsAreShownSeparately()
    {
        using var json = JsonDocument.Parse("""
            {"status":"hand = 1","hand_count":1,"pipeline_age_ms":270,"reason":"",
             "hands":[{"x":0.6,"y":0.3,"width":0.1,"height":0.2,"confidence":0.97}]}
            """);
        var hand = CameraView.Parse(json.RootElement, CurtainData.Now);
        var clear = new HandsView(true, false, [], [], "", 0, CurtainData.Now);
        var state = Picking("IDLE") with { Camera = hand, Hands = clear with { Hands = [new(1, 2, 3)] } };
        var window = new MainWindow(new MonitorOptions(), startServices: false);
        try
        {
            window.Show();
            window.SetMode(MainWindow.ViewMode.Sensors);
            window.RenderSnapshot(state);
            using var screenshot = window.CaptureRenderedFrame();
            Assert.NotNull(screenshot);
            if (Environment.GetEnvironmentVariable("SENSORS_PNG") is { } path) screenshot.Save(path);
        }
        finally { window.Close(); }
        var panel = new SensorPanel();
        panel.Update(state);
        Assert.Equal("R2C3", panel.XyTitle);
        Assert.Equal("HAND DETECTED", panel.HandTitle);
        Assert.Contains("97%", panel.HandDetail);
        panel.Update(state with { Hands = clear });                       // camera only
        Assert.Equal("CLEAR", panel.XyTitle);
        Assert.Equal("HAND DETECTED", panel.HandTitle);
        panel.Update(state with { Camera = null, Hands = clear with { Candidates = [new(0, 2, 0)] } });
        Assert.Equal("NOT CONFIRMED", panel.XyTitle);
        Assert.Contains("Row (GL-R): 2", panel.XyDetail);
        Assert.Equal("NO DATA", panel.HandTitle);
    }

    [Fact]
    public void ABriefDetectionIsNotShownAsAHand()
    {
        static CameraView See(double t, double confidence) => new(true, confidence > 0 ? 1 : 0, 270, "", t,
            confidence > 0 ? [new(0.5, 0.3, 0.1, 0.1, confidence)] : []);
        var flash = new HandFilter();
        foreach (double t in new[] { 1.0, 1.08, 1.16, 1.24 }) Assert.False(flash.Apply(See(t, 0.95)).Steady);
        Assert.False(flash.Apply(See(1.3, 0)).Steady);
        Assert.False(flash.Apply(See(3.0, 0.95)).Steady);   // a new flash starts again
        var hidden = new HandFilter();                      // seen going in and coming out
        hidden.Apply(See(1.0, 0.95));
        hidden.Apply(See(1.1, 0));
        Assert.True(hidden.Apply(See(1.5, 0.45)).Steady);
        var weak = new HandFilter();
        foreach (double t in new[] { 1.0, 1.3, 1.6 }) Assert.False(weak.Apply(See(t, 0.6)).Steady);

        var panel = new SensorPanel();
        panel.Update(Picking("IDLE") with { Camera = See(1.0, 0.95) with { Steady = false } });
        Assert.Equal("NO HAND", panel.HandTitle);
        Assert.Contains("ignored", panel.HandDetail);
    }

    private static ReachTiming Timed(int id, double seen, double curtain, double confirmed)
    {
        static string time(double t) => $"{{\"sec\":{(int)t},\"nanosec\":{(long)Math.Round((t - (int)t) * 1e9)}}}";
        using var json = JsonDocument.Parse($"{{\"visit_id\":{id},\"cell\":\"R2C3\",\"hand_seen\":{time(seen)}," +
            $"\"curtain\":{time(curtain)},\"confirmed\":{time(confirmed)}}}");
        return ReachTiming.Parse(json.RootElement);
    }

    [AvaloniaFact]
    public void TimingPageRecordsFromHandSeenToConfirmed()
    {
        string folder = Path.Combine(Path.GetTempPath(), "timing_" + Guid.NewGuid());
        var window = new MainWindow(new MonitorOptions { LogDirectory = folder }, startServices: false);
        try
        {
            window.Show();
            window.SetMode(MainWindow.ViewMode.Timing);
            window.Timing.Add(Timed(1, 100, 100.2, 100.9));   // before Start: shown, not saved
            window.RecordTiming(true);
            Assert.Empty(window.Timing.Results);
            window.SetMode(MainWindow.ViewMode.Cells);              // recording goes on
            window.Timing.Add(Timed(2, 110, 110.25, 111));
            window.Timing.Add(Timed(3, 120, 120.15, 121.2));
            window.SetMode(MainWindow.ViewMode.Timing);
            window.RenderSnapshot(Picking("IDLE"));
            using var screenshot = window.CaptureRenderedFrame();
            Assert.NotNull(screenshot);
            if (Environment.GetEnvironmentVariable("TIMING_PNG") is { } path) screenshot.Save(path);
            var panel = new TimingPanel();
            panel.Update(window.Timing, null);
            Assert.Equal("1200 ms", panel.Big);
            Assert.Equal(["2", "R2C3", "150", "1050", "1200"], Enumerable.Range(0, 5).Select(c => panel.Cell(1, c)));
            Assert.Equal("1100", panel.Cell(11, 4));                // mean
            window.RecordTiming(false);
            string[] lines = File.ReadAllLines(window.Timing.Path);
            Assert.Equal(TimingRecorder.Header, lines[0]);
            Assert.Equal(3, lines.Length);
            Assert.EndsWith("250.0,750.0,1000.0", lines[1]);
            string[] summary = File.ReadAllLines(window.Timing.Path.Replace(".csv", "_summary.csv"));
            Assert.Equal("hand seen to confirmed,2,1100.0,141.4,1000.0,1200.0", summary[3]);
            string first = window.Timing.Path;
            window.RecordTiming(true);                              // a new file, not the old one
            Assert.NotEqual(first, window.Timing.Path);
        }
        finally { window.Close(); if (Directory.Exists(folder)) Directory.Delete(folder, true); }
    }
}
