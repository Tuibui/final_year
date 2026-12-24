using System.Net.WebSockets;
using System.Text;
using System.Text.Json;

namespace LightCurtainMonitor;

public sealed class RosbridgeClient(MonitorOptions options)
{
    private readonly object _gate = new();
    private AxisFrame? _x, _y;
    private HandsView? _hands;
    private LatencyView? _latency;
    private PickView? _pick;
    private CameraView? _camera;
    private readonly HandFilter _handFilter = new();
    private ClientWebSocket? _socket;
    public TimingRecorder Timing { get; } = new();
    private readonly SemaphoreSlim _send = new(1, 1);
    private string? _xError, _yError;
    private bool _connected;
    private string _detail = "Not connected";

    public ShelfSnapshot Snapshot()
    {
        lock (_gate)
        {
            double now = CurtainData.Now;
            var hands = _connected && _hands != null && (now - _hands.ReceivedAt) * 1000 <= options.StaleAfterMs
                ? _hands : null;
            var latency = _connected && _latency != null && (now - _latency.ReceivedAt) * 1000 <= 3000
                ? _latency : null;
            var pick = _connected && _pick != null && (now - _pick.ReceivedAt) * 1000 <= 3000 ? _pick : null;
            return new(AxisView.Create(options.X, _x, _xError, _connected, now, options.StaleAfterMs),
                AxisView.Create(options.Y, _y, _yError, _connected, now, options.StaleAfterMs),
                _connected, _detail, options.Demo, hands, latency, pick,
                _connected && _camera != null && now - _camera.ReceivedAt <= 2 ? _camera : null);
        }
    }

    public void Reset(string detail)
    {
        lock (_gate)
        {
            _connected = false;
            _detail = detail;
            _x = _y = null;
            _xError = _yError = null;
            _hands = null;
            _latency = null;
            _pick = null;
            _camera = null;
        }
    }

    /// <summary>Send the pick list ("R1C1, R2C3"; empty clears it) to shelf_mapper.</summary>
    public Task SetPickListAsync(string cells) =>
        PublishAsync(options.PickListTopic, "std_msgs/msg/String", new { data = cells });

    /// <summary>Ask latency_probe to clear its statistics and start new CSV files.</summary>
    public Task ResetLatencyAsync() => PublishAsync(options.LatencyResetTopic, "std_msgs/msg/Empty", new { });

    private async Task PublishAsync(string topic, string type, object message)
    {
        var socket = _socket;
        if (socket is not { State: WebSocketState.Open } || topic.Length == 0) return;
        await _send.WaitAsync();
        try
        {
            foreach (object packet in new object[] {
                new { op = "advertise", topic, type },
                new { op = "publish", topic, msg = message } })
            {
                byte[] bytes = JsonSerializer.SerializeToUtf8Bytes(packet);
                await socket.SendAsync(new ArraySegment<byte>(bytes), WebSocketMessageType.Text, true, CancellationToken.None);
            }
        }
        finally { _send.Release(); }
    }

    public async Task RunAsync(string endpoint, CancellationToken cancellation)
    {
        while (!cancellation.IsCancellationRequested)
        {
            Reset("Connecting to ROSbridge...");
            using var socket = new ClientWebSocket();
            socket.Options.KeepAliveInterval = TimeSpan.FromSeconds(10);
            try
            {
                using var connectTimeout = CancellationTokenSource.CreateLinkedTokenSource(cancellation);
                connectTimeout.CancelAfter(TimeSpan.FromSeconds(5));
                await socket.ConnectAsync(new Uri(endpoint), connectTimeout.Token);
                await Subscribe(socket, "shelf-x", options.X.Topic, cancellation);
                await Subscribe(socket, "shelf-y", options.Y.Topic, cancellation);
                if (options.HandsTopic.Length > 0)
                    await Subscribe(socket, "shelf-hands", options.HandsTopic, cancellation,
                        "light_curtain/msg/ShelfHands");
                if (options.LatencyTopic.Length > 0)
                    await Subscribe(socket, "latency", options.LatencyTopic, cancellation,
                        "light_curtain/msg/LatencyStats");
                if (options.PickStatusTopic.Length > 0)
                    await Subscribe(socket, "pick", options.PickStatusTopic, cancellation,
                        "light_curtain/msg/PickStatus");
                if (options.CameraTopic.Length > 0)
                    await Subscribe(socket, "camera", options.CameraTopic, cancellation,
                        "hand_detect/msg/Inspection");
                if (options.TimingTopic.Length > 0)   // every message: each one is a different reach
                    await Subscribe(socket, "timing", options.TimingTopic, cancellation,
                        "pick_fusion/msg/PickTiming", throttleMs: 0);
                _socket = socket;
                lock (_gate) { _connected = true; _detail = "ROSbridge connected"; }
                var buffer = new byte[16 * 1024];
                while (socket.State == WebSocketState.Open && !cancellation.IsCancellationRequested)
                {
                    using var packet = new MemoryStream();
                    WebSocketReceiveResult fragment;
                    do
                    {
                        fragment = await socket.ReceiveAsync(new ArraySegment<byte>(buffer), cancellation);
                        if (fragment.MessageType == WebSocketMessageType.Close)
                            throw new WebSocketException("ROSbridge closed the connection.");
                        if (fragment.MessageType != WebSocketMessageType.Text || packet.Length + fragment.Count > 1_048_576)
                            throw new FormatException("Unsupported or oversized ROSbridge message.");
                        packet.Write(buffer, 0, fragment.Count);
                    } while (!fragment.EndOfMessage);
                    ProcessPacket(packet.ToArray());
                }
            }
            catch (OperationCanceledException) when (cancellation.IsCancellationRequested) { break; }
            catch (Exception error) when (error is WebSocketException or OperationCanceledException or
                IOException or JsonException or FormatException or InvalidOperationException)
            {
                Reset($"Disconnected: {error.Message}");
            }
            if (!cancellation.IsCancellationRequested)
            {
                try { await Task.Delay(1500, cancellation); }
                catch (OperationCanceledException) { break; }
            }
        }
        Reset("Disconnected");
    }

    private static Task Subscribe(ClientWebSocket socket, string id, string topic, CancellationToken token,
        string type = "light_curtain/msg/CurtainStatus", int throttleMs = 100)
    {
        byte[] bytes = JsonSerializer.SerializeToUtf8Bytes(new
        {
            op = "subscribe", id, topic, type,
            throttle_rate = throttleMs, queue_length = throttleMs > 0 ? 1 : 0
        });
        return socket.SendAsync(new ArraySegment<byte>(bytes), WebSocketMessageType.Text, true, token);
    }

    private void ProcessPacket(byte[] bytes)
    {
        using var json = JsonDocument.Parse(bytes);
        var root = json.RootElement;
        if (!root.TryGetProperty("op", out var op)) return;
        if (op.GetString() == "status" && root.TryGetProperty("level", out var level) && level.GetString() == "error")
        {
            string id = root.TryGetProperty("id", out var identifier) ? identifier.GetString() ?? "" : "";
            string reason = root.TryGetProperty("msg", out var msg) ? msg.ToString() : "ROS subscription error";
            lock (_gate)
            {
                if (id is "shelf-x" or "") _xError = reason;
                if (id is "shelf-y" or "") _yError = reason;
            }
            return;
        }
        if (op.GetString() != "publish" || !root.TryGetProperty("topic", out var topicValue)) return;
        string? topic = topicValue.GetString();
        if (options.PickStatusTopic.Length > 0 && topic == options.PickStatusTopic)
        {
            try
            {
                var pick = PickView.Parse(root.GetProperty("msg"), CurtainData.Now);
                lock (_gate) _pick = pick;
            }
            catch (Exception error) when (error is JsonException or InvalidOperationException or KeyNotFoundException)
            {
                lock (_gate) _pick = null;
            }
            return;
        }
        if (options.TimingTopic.Length > 0 && topic == options.TimingTopic)
        {
            try { Timing.Add(ReachTiming.Parse(root.GetProperty("msg"))); }
            catch (Exception error) when (error is JsonException or FormatException or IOException or
                InvalidOperationException or KeyNotFoundException) { }
            return;
        }
        if (options.CameraTopic.Length > 0 && topic == options.CameraTopic)
        {
            try
            {
                var camera = _handFilter.Apply(CameraView.Parse(root.GetProperty("msg"), CurtainData.Now));
                lock (_gate) _camera = camera;
            }
            catch (Exception error) when (error is JsonException or FormatException or
                InvalidOperationException or KeyNotFoundException)
            {
                lock (_gate) _camera = null;
            }
            return;
        }
        if (options.LatencyTopic.Length > 0 && topic == options.LatencyTopic)
        {
            try
            {
                var latency = LatencyView.Parse(root.GetProperty("msg"), CurtainData.Now);
                lock (_gate) _latency = latency;
            }
            catch (Exception error) when (error is JsonException or InvalidOperationException or KeyNotFoundException)
            {
                lock (_gate) _latency = null;
            }
            return;
        }
        if (options.HandsTopic.Length > 0 && topic == options.HandsTopic)
        {
            try
            {
                var hands = HandsView.Parse(root.GetProperty("msg"), CurtainData.Now);
                lock (_gate) _hands = hands;
            }
            catch (Exception error) when (error is JsonException or FormatException or
                InvalidOperationException or KeyNotFoundException)
            {
                lock (_gate) _hands = null;
            }
            return;
        }
        if (topic != options.X.Topic && topic != options.Y.Topic) return;
        bool xAxis = topic == options.X.Topic;
        try
        {
            var frame = CurtainData.Parse(root.GetProperty("msg"),
                xAxis ? options.X.BeamCount : options.Y.BeamCount, CurtainData.Now);
            lock (_gate)
            {
                if (xAxis) { _x = frame; _xError = null; }
                else { _y = frame; _yError = null; }
            }
        }
        catch (Exception error) when (error is JsonException or FormatException or
            InvalidOperationException or KeyNotFoundException or OverflowException)
        {
            lock (_gate)
            {
                if (xAxis) { _x = null; _xError = $"Invalid axis data: {error.Message}"; }
                else { _y = null; _yError = $"Invalid axis data: {error.Message}"; }
            }
        }
    }

    public void UpdateDemo(bool both, int step)
    {
        double now = CurtainData.Now;
        long stamp = (long)(now * 1_000_000_000);
        AxisFrame MakeFrame(AxisOptions axis, int center) => new(
            Enumerable.Range(0, axis.BeamCount)
                .Select(i => new BeamReading(Math.Abs(i - center) <= 2, 0)).ToArray(), stamp, now);
        lock (_gate)
        {
            _connected = true;
            _detail = "DEMO / synthetic data / no hardware connection";
            int xCenter = 16 + step % 12, yCenter = 32;
            _x = MakeFrame(options.X, xCenter);
            _y = both ? MakeFrame(options.Y, yCenter) : null;
            int row = options.X.DisplayIndex(xCenter) * options.Rows / options.X.BeamCount + 1;
            int col = options.Y.DisplayIndex(Math.Min(yCenter, options.Y.BeamCount - 1)) * options.Cols / options.Y.BeamCount + 1;
            _hands = both ? new(true, false, [new(1, row, col)], [], "DEMO", 0, now) : null;
            _latency = new(new Dictionary<string, double>
            {
                ["entry_count"] = 12 + step / 10, ["entry_median_ms"] = 104, ["entry_p95_ms"] = 131,
                ["entry_min_ms"] = 78, ["entry_max_ms"] = 140, ["entry_last_ms"] = 96 + step % 7 * 6,
                ["exit_count"] = 11 + step / 10, ["exit_median_ms"] = 92, ["exit_p95_ms"] = 120,
                ["exit_min_ms"] = 70, ["exit_max_ms"] = 126, ["exit_last_ms"] = 88,
                ["x_period_ms"] = 20.1, ["x_period_p95_ms"] = 23.5, ["x_read_ms"] = 3.2, ["x_read_p95_ms"] = 5.0,
                ["y_period_ms"] = 31.0, ["y_period_p95_ms"] = 34.0, ["y_read_ms"] = 0.8, ["y_read_p95_ms"] = 1.0,
                ["y_transport_ms"] = 6.9, ["x_pipeline_ms"] = 13.3, ["y_pipeline_ms"] = 23.2,
            }, "~/kosen/runtime/light_curtain/latency/latency_DEMO_events.csv", "DEMO", now);
        }
    }
}
