// rosbridge v2 프로토콜 (JSON over WebSocket) 중 이 뷰어가 쓰는 부분: subscribe / unsubscribe / publish 받기
// UnityEngine 을 쓰지 않아서 Unity 밖(dotnet test)에서도 시험할 수 있다.
using Newtonsoft.Json;
using Newtonsoft.Json.Linq;

namespace SingularityViewer.Core
{
    public static class RosbridgeProtocol
    {
        /// 토픽 구독 요청. throttleMs 를 주면 rosbridge 가 그보다 자주 보내지 않는다 (0 = 제한 없음)
        public static string Subscribe(string id, string topic, string type, int throttleMs = 0)
        {
            var o = new JObject
            {
                ["op"] = "subscribe",
                ["id"] = id,
                ["topic"] = topic,
                ["type"] = type,
            };
            if (throttleMs > 0)
                o["throttle_rate"] = throttleMs;
            return o.ToString(Formatting.None);
        }

        public static string Unsubscribe(string id, string topic)
            => new JObject { ["op"] = "unsubscribe", ["id"] = id, ["topic"] = topic }.ToString(Formatting.None);

        /// rosbridge 가 보낸 메시지가 토픽 publish 이면 토픽 이름과 msg 를 돌려준다.
        /// 다른 op(status 등)이거나 JSON 이 깨졌으면 false
        public static bool TryParsePublish(string json, out string topic, out JObject msg)
        {
            topic = null;
            msg = null;
            JObject o;
            try
            {
                o = JObject.Parse(json);
            }
            catch (JsonException)
            {
                return false;
            }
            if ((string)o["op"] != "publish")
                return false;
            topic = (string)o["topic"];
            msg = o["msg"] as JObject;
            return topic != null && msg != null;
        }
    }
}
