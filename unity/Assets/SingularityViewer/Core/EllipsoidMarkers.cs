// /manipulability_ellipsoid (visualization_msgs/MarkerArray) 의 SPHERE 마커 → 타원체 목록
// 만드는 쪽: m0609_ros_analyzer.py 의 publish_ellipsoids()  (ns 'arm' / 'wrist' / 'linear')
using System.Collections.Generic;
using Newtonsoft.Json.Linq;

namespace SingularityViewer.Core
{
    public sealed class Ellipsoid
    {
        public string Ns;
        public int Id;
        public Vec3 Position;      // ROS 좌표 (m)
        public Quat Orientation;   // ROS 좌표
        public Vec3 Scale;         // 지름 (m), 마커 x·y·z 축 방향
        public double R, G, B, A;
        public bool Delete;        // action DELETE: 이 마커만 지움
        public bool DeleteAll;     // action DELETEALL: 모두 지움
    }

    public static class EllipsoidMarkers
    {
        const int SPHERE = 2, DELETE = 2, DELETEALL = 3;

        public static List<Ellipsoid> Parse(JObject markerArray)
        {
            var list = new List<Ellipsoid>();
            if (!(markerArray?["markers"] is JArray markers))
                return list;
            foreach (var t in markers)
            {
                if (!(t is JObject m))
                    continue;
                int action = (int?)m["action"] ?? 0;
                if (action != DELETE && action != DELETEALL && ((int?)m["type"] ?? -1) != SPHERE)
                    continue;
                var p = m["pose"]?["position"];
                var o = m["pose"]?["orientation"];
                var s = m["scale"];
                var c = m["color"];
                list.Add(new Ellipsoid
                {
                    Ns = (string)m["ns"] ?? "",
                    Id = (int?)m["id"] ?? 0,
                    Position = new Vec3(D(p, "x"), D(p, "y"), D(p, "z")),
                    Orientation = new Quat(D(o, "x"), D(o, "y"), D(o, "z"), D(o, "w", 1)),
                    Scale = new Vec3(D(s, "x"), D(s, "y"), D(s, "z")),
                    R = D(c, "r"), G = D(c, "g"), B = D(c, "b"), A = D(c, "a", 1),
                    Delete = action == DELETE,
                    DeleteAll = action == DELETEALL,
                });
            }
            return list;
        }

        static double D(JToken o, string key, double def = 0) => (double?)o?[key] ?? def;
    }
}
