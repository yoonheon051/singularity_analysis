// 뷰어 본체: rosbridge 에서 분석 결과를 받아 로봇팔·타원체·정보 패널에 넘긴다.
// 로봇을 움직이지 않는다. 분석 노드(ROS2, Python)가 계산한 결과를 보여 주기만 한다.
//   /singularity/status         std_msgs/String (JSON)        → 관절 자세·관절별 위험도·지표 패널
//   /manipulability_ellipsoid   visualization_msgs/MarkerArray → 가동성 타원체
using SingularityViewer.Core;
using UnityEngine;

namespace SingularityViewer
{
    [RequireComponent(typeof(RosbridgeClient))]
    public class ViewerController : MonoBehaviour
    {
        public const string StatusTopic = "/singularity/status";
        public const string EllipsoidTopic = "/manipulability_ellipsoid";

        public ArmView arm;
        public EllipsoidView ellipsoids;
        [Tooltip("타원체 토픽도 받기 (RViz 와 같은 타원체)")]
        public bool showEllipsoids = true;
        [Tooltip("타원체 토픽을 최대 이 간격(ms)으로 받음")]
        public int ellipsoidThrottleMs = 50;
        [Tooltip("이 시간(초) 동안 새 상태가 없으면 '데이터 없음'으로 표시")]
        public float staleSeconds = 2f;

        public SingularityStatus Latest { get; private set; }
        public float LastStatusTime { get; private set; } = -1f;
        public bool IsStale => LastStatusTime < 0 || Time.unscaledTime - LastStatusTime > staleSeconds;
        public RosbridgeClient Client { get; private set; }

        void Awake()
        {
            Client = GetComponent<RosbridgeClient>();
            Client.Subscribe(StatusTopic, "std_msgs/msg/String", msg =>
            {
                var s = SingularityStatus.FromStringMsg(msg);
                if (s == null)
                    return;
                Latest = s;
                LastStatusTime = Time.unscaledTime;
                if (arm != null) arm.Apply(s);
            });
            if (showEllipsoids)
                Client.Subscribe(EllipsoidTopic, "visualization_msgs/msg/MarkerArray", msg =>
                {
                    if (ellipsoids != null) ellipsoids.Apply(EllipsoidMarkers.Parse(msg));
                }, ellipsoidThrottleMs);
        }
    }
}
