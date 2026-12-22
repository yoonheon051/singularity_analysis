// rosbridge_websocket 에 붙어 토픽을 받는 클라이언트.
// 받기는 백그라운드 작업에서 하고, 받은 글은 큐에 넣어 두었다가 Update(메인 스레드)에서 구독자에게 넘긴다.
// 끊기면 reconnectSeconds 마다 다시 붙고, 붙을 때마다 구독을 다시 보낸다 (rosbridge 를 나중에 켜도 됨).
using System;
using System.Collections.Concurrent;
using System.Collections.Generic;
using System.Net.WebSockets;
using System.Text;
using System.Threading;
using System.Threading.Tasks;
using Newtonsoft.Json.Linq;
using SingularityViewer.Core;
using UnityEngine;

namespace SingularityViewer
{
    public class RosbridgeClient : MonoBehaviour
    {
        [Tooltip("rosbridge 주소. ROS PC 의 IP 로 바꾸세요. 명령줄 --ws=ws://... 로도 바꿀 수 있어요")]
        public string url = "ws://localhost:9090";
        public float reconnectSeconds = 2f;

        public enum State { Disconnected, Connecting, Connected }
        public State Current => (State)Volatile.Read(ref state);
        public string LastError { get; private set; }
        public int ReceivedCount { get; private set; }

        struct Sub { public string Id, Topic, Type; public int ThrottleMs; }

        readonly List<Sub> subs = new List<Sub>();
        readonly Dictionary<string, Action<JObject>> handlers = new Dictionary<string, Action<JObject>>();
        readonly ConcurrentQueue<string> inbox = new ConcurrentQueue<string>();
        CancellationTokenSource cts;
        int state;
        volatile string error;

        /// 토픽 구독. 핸들러는 메인 스레드에서 msg(JSON) 로 불린다
        public void Subscribe(string topic, string type, Action<JObject> handler, int throttleMs = 0)
        {
            var s = new Sub { Id = "unity_" + topic.Trim('/').Replace('/', '_'), Topic = topic, Type = type, ThrottleMs = throttleMs };
            subs.Add(s);
            handlers[topic] = handler;
        }

        void Awake()
        {
            foreach (var arg in Environment.GetCommandLineArgs())
                if (arg.StartsWith("--ws="))
                    url = arg.Substring(5);
        }

        // 연결은 Start 에서 시작: 다른 컴포넌트가 Awake 에서 Subscribe 를 다 마친 뒤
        bool started;

        void Start()
        {
            started = true;
            Connect();
        }

        void OnEnable()
        {
            if (started)
                Connect();
        }

        void OnDisable() => Stop();

        void Connect()
        {
            Stop();
            cts = new CancellationTokenSource();
            var token = cts.Token;
            var snapshot = subs.ToArray();   // 구독 목록은 복사해서 넘김 (백그라운드에서 읽음)
            string target = url;
            _ = Task.Run(() => RunAsync(target, snapshot, token));  // 메인 스레드(Unity) 밖에서 받기
        }

        void Stop()
        {
            cts?.Cancel();
            cts = null;
        }

        /// 주소를 바꿔서 다시 붙기 (화면의 주소 입력칸에서 부름)
        public void Reconnect(string newUrl)
        {
            url = newUrl;
            Connect();
        }

        void Update()
        {
            LastError = error;
            int n = 0;
            while (n++ < 200 && inbox.TryDequeue(out var text))
            {
                if (!RosbridgeProtocol.TryParsePublish(text, out var topic, out var msg))
                    continue;
                ReceivedCount++;
                if (handlers.TryGetValue(topic, out var h))
                {
                    try { h(msg); }
                    catch (Exception e) { Debug.LogException(e); }
                }
            }
        }

        async Task RunAsync(string target, Sub[] subs, CancellationToken ct)
        {
            while (!ct.IsCancellationRequested)
            {
                Volatile.Write(ref state, (int)State.Connecting);
                using (var ws = new ClientWebSocket())
                {
                    try
                    {
                        await ws.ConnectAsync(new Uri(target), ct);
                        Volatile.Write(ref state, (int)State.Connected);
                        error = null;
                        foreach (var s in subs)
                            await Send(ws, RosbridgeProtocol.Subscribe(s.Id, s.Topic, s.Type, s.ThrottleMs), ct);
                        await ReceiveLoop(ws, ct);
                    }
                    catch (OperationCanceledException) when (ct.IsCancellationRequested)
                    {
                        break;
                    }
                    catch (Exception e)
                    {
                        error = e.Message;
                    }
                }
                Volatile.Write(ref state, (int)State.Disconnected);
                try { await Task.Delay(TimeSpan.FromSeconds(reconnectSeconds), ct); }
                catch (OperationCanceledException) { break; }
            }
            // 취소된 뒤에는 상태를 쓰지 않음: 그사이 새로 시작한 연결의 상태를 덮어쓰지 않게
        }

        async Task ReceiveLoop(ClientWebSocket ws, CancellationToken ct)
        {
            var buf = new byte[64 * 1024];
            var sb = new StringBuilder();
            while (ws.State == WebSocketState.Open && !ct.IsCancellationRequested)
            {
                var r = await ws.ReceiveAsync(new ArraySegment<byte>(buf), ct);
                if (r.MessageType == WebSocketMessageType.Close)
                {
                    error = "rosbridge 가 연결을 닫았어요";
                    return;
                }
                sb.Append(Encoding.UTF8.GetString(buf, 0, r.Count));
                if (!r.EndOfMessage)
                    continue;
                inbox.Enqueue(sb.ToString());
                sb.Clear();
                while (inbox.Count > 500 && inbox.TryDequeue(out _)) { }  // 화면이 멈춰 있어도 메모리가 계속 늘지 않게
            }
        }

        static Task Send(ClientWebSocket ws, string text, CancellationToken ct)
            => ws.SendAsync(new ArraySegment<byte>(Encoding.UTF8.GetBytes(text)), WebSocketMessageType.Text, true, ct);
    }
}
