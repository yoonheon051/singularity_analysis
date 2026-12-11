using System;
using System.IO;
using Newtonsoft.Json.Linq;
using SingularityViewer.Core;
using Xunit;

namespace SingularityViewer.Core.Tests
{
    public class RosbridgeProtocolTests
    {
        [Fact]
        public void Subscribe_message_has_op_topic_type_and_optional_throttle()
        {
            var o = JObject.Parse(RosbridgeProtocol.Subscribe("id1", "/singularity/status", "std_msgs/msg/String"));
            Assert.Equal("subscribe", (string)o["op"]);
            Assert.Equal("id1", (string)o["id"]);
            Assert.Equal("/singularity/status", (string)o["topic"]);
            Assert.Equal("std_msgs/msg/String", (string)o["type"]);
            Assert.Null(o["throttle_rate"]);

            var t = JObject.Parse(RosbridgeProtocol.Subscribe("id2", "/x", "a/msg/B", 50));
            Assert.Equal(50, (int)t["throttle_rate"]);
        }

        [Fact]
        public void TryParsePublish_accepts_publish_only()
        {
            Assert.True(RosbridgeProtocol.TryParsePublish(
                "{\"op\":\"publish\",\"topic\":\"/singularity/status\",\"msg\":{\"data\":\"{}\"}}", out var topic, out var msg));
            Assert.Equal("/singularity/status", topic);
            Assert.Equal("{}", (string)msg["data"]);

            Assert.False(RosbridgeProtocol.TryParsePublish("{\"op\":\"status\",\"level\":\"error\"}", out _, out _));
            Assert.False(RosbridgeProtocol.TryParsePublish("{\"op\":\"publish\",\"topic\":\"/x\"}", out _, out _));
            Assert.False(RosbridgeProtocol.TryParsePublish("not json", out _, out _));
        }
    }

    public class StatusTests
    {
        static string Sample => File.ReadAllText(Path.Combine(AppContext.BaseDirectory, "fixtures", "status_sample.json"));

        [Fact]
        public void Parses_the_sample_status()
        {
            var s = SingularityStatus.Parse(Sample);

            Assert.Equal("caution", s.Level);
            Assert.Equal(0.6, s.Risk);
            Assert.Equal("wrist", s.Dominant);
            Assert.Equal(6, s.Q.Length);
            Assert.Equal(41.7, s.ConditionNumber);

            var w = s.Kind("wrist");
            Assert.Equal("deg", w.Unit);
            Assert.Equal(1.6, w.Eta);
            Assert.Equal(5, w.Escape.Joint);
            Assert.Equal(1, w.Escape.Direction);
            Assert.Null(s.Kind("elbow").Rate);
            Assert.Null(s.Kind("shoulder").Escape);
            Assert.Null(s.Kind("nope"));

            Assert.Equal(new double?[] { null, null, null, 1.6, 1.6, 1.6 }, s.JointEta);
            Assert.Equal(0.6, s.JointRisk[4]);
            Assert.True(s.Geometry.IsValid);
            Assert.Equal(0.135, s.Geometry.Joints[0][2]);
        }

        [Fact]
        public void Parses_real_analyzer_output()
        {
            // singularity.build_status() 가 손목 특이점 근처 자세(q5 = 0.05)에서 실제로 만든 JSON
            var s = SingularityStatus.Parse(File.ReadAllText(Path.Combine(AppContext.BaseDirectory, "fixtures", "status_wrist_near_real.json")));

            Assert.Equal("danger", s.Level);
            Assert.Equal("wrist", s.Type);
            Assert.Equal(1.0, s.Risk);
            Assert.Equal(5, s.Kind("wrist").Escape.Joint);
            Assert.True(s.Geometry.IsValid);
            Assert.Equal(1.0, s.JointRisk[4]);
            Assert.Equal(0.1345, s.Geometry.Joints[0][2], 6);
            // 손목 4·5번 관절 원점이 겹치는 M0609 구조 그대로
            Assert.Equal(s.Geometry.Joints[3], s.Geometry.Joints[4]);
        }

        [Fact]
        public void Nulls_from_python_become_null()
        {
            // 관절 속도를 아직 모르고 특이점이 완전히 겹친 순간 (inf → null), URDF 링크가 없어 그림 정보도 없음
            var s = SingularityStatus.Parse("{\"q\":[0,0,0,0,0,0],\"qdot\":null,\"type\":\"wrist\",\"level\":\"danger\",\"risk\":1.0,"
                + "\"condition_number\":null,\"kinds\":{},\"joint_risk\":null,\"joint_eta\":null,\"geometry\":null}");

            Assert.Null(s.Qdot);
            Assert.Null(s.ConditionNumber);
            Assert.Null(s.JointRisk);
            Assert.Null(s.Geometry);
            Assert.Equal("∞", ViewText.Number(s.ConditionNumber));
        }

        [Fact]
        public void Broken_or_empty_json_gives_null()
        {
            Assert.Null(SingularityStatus.Parse("{broken"));
            Assert.Null(SingularityStatus.Parse(""));
            Assert.Null(SingularityStatus.FromStringMsg(null));
            Assert.Null(SingularityStatus.FromStringMsg(new JObject()));
        }

        [Fact]
        public void Geometry_with_wrong_shape_is_not_valid()
        {
            var g = SingularityStatus.Parse("{\"geometry\":{\"base\":[0,0,0],\"joints\":[[0,0,0]],\"axes\":[]}}").Geometry;
            Assert.False(g.IsValid);
        }
    }

    public class RosFrameTests
    {
        // 보통의 쿼터니언 회전 v' = q v q*  (손잡이와 상관없이 좌표에 대해 같은 식)
        static Vec3 Rotate(Quat q, Vec3 v)
        {
            double ux = q.X, uy = q.Y, uz = q.Z, s = q.W;
            double dot = ux * v.X + uy * v.Y + uz * v.Z, uu = ux * ux + uy * uy + uz * uz;
            double cx = uy * v.Z - uz * v.Y, cy = uz * v.X - ux * v.Z, cz = ux * v.Y - uy * v.X;
            return new Vec3(2 * dot * ux + (s * s - uu) * v.X + 2 * s * cx,
                            2 * dot * uy + (s * s - uu) * v.Y + 2 * s * cy,
                            2 * dot * uz + (s * s - uu) * v.Z + 2 * s * cz);
        }

        static void Near(Vec3 a, Vec3 b)
        {
            Assert.Equal(a.X, b.X, 9);
            Assert.Equal(a.Y, b.Y, 9);
            Assert.Equal(a.Z, b.Z, 9);
        }

        [Fact]
        public void Axes_map_forward_left_up_to_unity()
        {
            Near(new Vec3(0, 0, 1), RosFrame.ToUnity(1, 0, 0));   // ROS 앞 → Unity 앞(z)
            Near(new Vec3(-1, 0, 0), RosFrame.ToUnity(0, 1, 0));  // ROS 왼쪽 → Unity 왼쪽(-x)
            Near(new Vec3(0, 1, 0), RosFrame.ToUnity(0, 0, 1));   // ROS 위 → Unity 위(y)
            Near(new Vec3(-0.2, 0.3, 0.1), RosFrame.ToUnity(new[] { 0.1, 0.2, 0.3 }));
        }

        [Theory]
        [InlineData(0, 0, 1, 90)]
        [InlineData(1, 0, 0, 30)]
        [InlineData(0.3, -0.5, 0.8, 137)]
        public void Rotation_commutes_with_position_mapping(double ax, double ay, double az, double deg)
        {
            // ROS 에서 돌린 뒤 바꾼 것 == 바꾼 뒤 Unity 쿼터니언으로 돌린 것
            double n = Math.Sqrt(ax * ax + ay * ay + az * az), h = deg * Math.PI / 360;
            var qRos = new Quat(ax / n * Math.Sin(h), ay / n * Math.Sin(h), az / n * Math.Sin(h), Math.Cos(h));
            var v = new Vec3(0.4, -0.7, 0.2);

            var r = Rotate(qRos, v);
            var expected = RosFrame.ToUnity(r.X, r.Y, r.Z);
            var qU = RosFrame.ToUnity(qRos.X, qRos.Y, qRos.Z, qRos.W);
            var actual = Rotate(qU, RosFrame.ToUnity(v.X, v.Y, v.Z));
            Near(expected, actual);
        }
    }

    public class EllipsoidMarkerTests
    {
        [Fact]
        public void Parses_sphere_markers_and_skips_other_types()
        {
            var json = JObject.Parse(@"{""markers"":[
                {""ns"":""arm"",""id"":0,""type"":2,""action"":0,
                 ""pose"":{""position"":{""x"":0.4,""y"":0,""z"":0.5},""orientation"":{""x"":0,""y"":0,""z"":0,""w"":1}},
                 ""scale"":{""x"":0.2,""y"":0.1,""z"":0.05},""color"":{""r"":0.2,""g"":0.8,""b"":0.3,""a"":0.45}},
                {""ns"":""text"",""id"":1,""type"":9,""action"":0},
                {""ns"":""wrist"",""id"":1,""type"":2,""action"":2},
                {""ns"":"""",""id"":0,""type"":0,""action"":3}
            ]}");

            var list = EllipsoidMarkers.Parse(json);

            Assert.Equal(3, list.Count);
            Assert.Equal("arm", list[0].Ns);
            Assert.Equal(0.5, list[0].Position.Z);
            Assert.Equal(0.05, list[0].Scale.Z);
            Assert.Equal(0.45, list[0].A);
            Assert.True(list[1].Delete);
            Assert.False(list[1].DeleteAll);
            Assert.True(list[2].DeleteAll);
            Assert.Empty(EllipsoidMarkers.Parse(new JObject()));
            Assert.Empty(EllipsoidMarkers.Parse(null));
        }
    }

    public class ViewTextTests
    {
        [Fact]
        public void Risk_colors_go_green_yellow_red()
        {
            Same(ViewText.Safe, ViewText.RiskColor(0));
            Same(ViewText.Caution, ViewText.RiskColor(0.5));
            Same(ViewText.Danger, ViewText.RiskColor(1));
            Same(ViewText.Danger, ViewText.RiskColor(3));
            Same(ViewText.Unknown, ViewText.RiskColor(null));
            var mid = ViewText.RiskColor(0.25);   // 초록과 노랑 사이
            Assert.InRange(mid.R, ViewText.Safe.R, ViewText.Caution.R);
        }

        static void Same(Rgb a, Rgb b)
        {
            Assert.Equal(a.R, b.R, 4);
            Assert.Equal(a.G, b.G, 4);
            Assert.Equal(a.B, b.B, 4);
        }

        [Fact]
        public void Korean_labels()
        {
            Assert.Equal("정상", ViewText.TypeName("normal"));
            Assert.Equal("손목+팔꿈치", ViewText.TypeName("wrist+elbow"));
            Assert.Equal("주의", ViewText.LevelName("caution"));
            Assert.Equal("10.4°", ViewText.Value(10.37, "deg"));
            Assert.Equal("4.0 cm", ViewText.Value(4, "cm"));
            Assert.Equal("1.6초", ViewText.Eta(1.6));
            Assert.Equal("-", ViewText.Eta(null));
            Assert.Equal("J5 + 방향", ViewText.Escape(new EscapeHint { Joint = 5, Direction = 1 }));
            Assert.Equal("J3 − 방향", ViewText.Escape(new EscapeHint { Joint = 3, Direction = -1 }));
        }
    }
}
