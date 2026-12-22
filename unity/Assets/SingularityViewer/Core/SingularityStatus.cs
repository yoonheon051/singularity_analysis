// 분석 노드(m0609_ros_analyzer)가 /singularity/status (std_msgs/String) 에 싣는 JSON.
// 만드는 쪽: singularity_analysis/singularity.py 의 build_status(), arm_geometry()
// 값이 계산되지 않으면(inf, 관절 속도를 아직 모름 등) null 로 온다 → C# 에서는 double? / null 배열
using System.Collections.Generic;
using Newtonsoft.Json;
using Newtonsoft.Json.Linq;

namespace SingularityViewer.Core
{
    public sealed class SingularityStatus
    {
        [JsonProperty("stamp")] public double? Stamp;
        [JsonProperty("q")] public double[] Q;                       // 관절각 6개 (rad)
        [JsonProperty("qdot")] public double[] Qdot;                 // 관절 속도 (rad/s), 모르면 null
        [JsonProperty("type")] public string Type;                   // 'normal' / 'wrist' / 'elbow+shoulder' ...
        [JsonProperty("level")] public string Level;                 // 'safe' / 'caution' / 'danger'
        [JsonProperty("risk")] public double? Risk;                  // 전체 근접도 0~1
        [JsonProperty("dominant")] public string Dominant;           // 가장 가까운 특이점 종류
        [JsonProperty("manipulability")] public double? Manipulability;
        [JsonProperty("condition_number")] public double? ConditionNumber;
        [JsonProperty("sigma_min")] public double? SigmaMin;
        [JsonProperty("warn_factor")] public double? WarnFactor;
        [JsonProperty("kinds")] public Dictionary<string, KindStatus> Kinds;
        [JsonProperty("joint_risk")] public double[] JointRisk;      // 관절별 위험도 0~1 (6개), 모르면 null
        [JsonProperty("joint_eta")] public double?[] JointEta;       // 관절별 도달 예상 시간(초), 관절마다 null 가능
        [JsonProperty("geometry")] public ArmGeometry Geometry;      // 로봇팔 그림용, URDF 링크가 없으면 null

        /// std_msgs/String 의 data (JSON 글자열) → 상태. 깨진 JSON 이면 null
        public static SingularityStatus Parse(string json)
        {
            if (string.IsNullOrWhiteSpace(json))
                return null;
            try
            {
                return JsonConvert.DeserializeObject<SingularityStatus>(json);
            }
            catch (JsonException)
            {
                return null;
            }
        }

        /// rosbridge publish 의 msg ({"data": "..."}) → 상태
        public static SingularityStatus FromStringMsg(JObject msg) => Parse((string)msg?["data"]);

        public KindStatus Kind(string kind)
            => Kinds != null && kind != null && Kinds.TryGetValue(kind, out var k) ? k : null;
    }

    public sealed class KindStatus
    {
        [JsonProperty("index")] public double? Index;            // 특이점 지표 0~1 (작을수록 가까움)
        [JsonProperty("limit")] public double Limit;             // 이 아래면 특이점으로 분류
        [JsonProperty("proximity")] public double Proximity;     // 근접도 0~1
        [JsonProperty("value")] public double? Value;            // 사람이 읽는 물리량 (deg 또는 cm)
        [JsonProperty("value_limit")] public double ValueLimit;
        [JsonProperty("value_warn")] public double ValueWarn;
        [JsonProperty("unit")] public string Unit;               // 'deg' / 'cm'
        [JsonProperty("rate")] public double? Rate;              // 지표 변화 속도 (1/s)
        [JsonProperty("eta")] public double? Eta;                // 임계값까지 남은 시간(초)
        [JsonProperty("escape")] public EscapeHint Escape;       // 벗어나려면 움직일 관절·방향
    }

    public sealed class EscapeHint
    {
        [JsonProperty("joint")] public int Joint;                // 1~6
        [JsonProperty("direction")] public int Direction;        // +1 / -1
    }

    /// ROS base 좌표계(m)의 관절 원점과 회전축
    public sealed class ArmGeometry
    {
        [JsonProperty("base")] public double[] Base;
        [JsonProperty("joints")] public double[][] Joints;       // 관절 1~6 원점 (link_1 ~ link_6)
        [JsonProperty("axes")] public double[][] Axes;           // 관절 1~6 회전축 단위벡터

        public bool IsValid
            => Base != null && Base.Length == 3 && Joints != null && Joints.Length == 6 && Axes != null && Axes.Length == 6
               && System.Array.TrueForAll(Joints, p => p != null && p.Length == 3)
               && System.Array.TrueForAll(Axes, p => p != null && p.Length == 3);
    }
}
