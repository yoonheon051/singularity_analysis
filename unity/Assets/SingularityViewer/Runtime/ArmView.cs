// /singularity/status 의 geometry(관절 원점·회전축)로 M0609 를 막대 모형으로 그린다.
// 관절 구는 관절별 위험도(joint_risk)로 초록 → 노랑 → 빨강, 회전축은 짧은 막대로 표시.
// 메시(STL)를 쓰지 않아서 URDF·메시 파일 없이 바로 돈다 (웹 대시보드의 로봇팔 그림과 같은 정보).
using SingularityViewer.Core;
using UnityEngine;

namespace SingularityViewer
{
    public class ArmView : MonoBehaviour
    {
        public Material material;           // 불투명 재질 (SceneBuilder 가 넣어 줌). 없으면 기본 재질
        public float jointRadius = 0.045f;
        public float linkRadius = 0.025f;
        public float axisLength = 0.12f;
        [Tooltip("새 자세로 따라가는 빠르기 (1/s). 0 이면 바로 이동")]
        public float smoothing = 20f;

        static readonly Color LinkColor = new Color(0.78f, 0.80f, 0.84f);
        static readonly Color BaseColor = new Color(0.35f, 0.37f, 0.42f);

        Transform baseBlock;
        readonly Transform[] joints = new Transform[6];
        readonly Transform[] links = new Transform[6];     // base→J1, J1→J2, ... J5→J6
        readonly Transform[] axes = new Transform[6];
        readonly Vector3[] target = new Vector3[7];         // 0 = base, 1~6 = 관절
        readonly Vector3[] shown = new Vector3[7];
        readonly Vector3[] axisDir = new Vector3[6];
        MaterialPropertyBlock mpb;
        bool hasPose;

        public bool HasPose => hasPose;
        public Vector3 JointPosition(int i) => shown[i + 1];   // 0~5, Unity 좌표 (이 오브젝트 기준)

        void Awake()
        {
            mpb = new MaterialPropertyBlock();
            baseBlock = Make(PrimitiveType.Cylinder, "base", BaseColor);
            baseBlock.localScale = new Vector3(0.2f, 0.02f, 0.2f);
            for (int i = 0; i < 6; i++)
            {
                links[i] = Make(PrimitiveType.Cylinder, $"link_{i}", LinkColor);
                joints[i] = Make(PrimitiveType.Sphere, $"joint_{i + 1}", ViewText.Unknown.ToColor());
                axes[i] = Make(PrimitiveType.Cylinder, $"axis_{i + 1}", new Color(0.3f, 0.55f, 0.95f));
            }
            SetVisible(false);
        }

        Transform Make(PrimitiveType type, string name, Color color)
        {
            var go = GameObject.CreatePrimitive(type);
            go.name = name;
            var col = go.GetComponent<Collider>();
            if (col != null) Destroy(col);
            go.transform.SetParent(transform, false);
            var r = go.GetComponent<Renderer>();
            if (material != null) r.sharedMaterial = material;
            Paint(r, color);
            return go.transform;
        }

        void Paint(Renderer r, Color c)
        {
            r.GetPropertyBlock(mpb);
            mpb.SetColor("_Color", c);
            mpb.SetColor("_BaseColor", c);  // URP Lit 을 쓸 때
            r.SetPropertyBlock(mpb);
        }

        void SetVisible(bool on)
        {
            foreach (Transform t in transform)
                t.gameObject.SetActive(on);
        }

        /// 새 상태를 받았을 때 (geometry 가 없으면 무시)
        public void Apply(SingularityStatus s)
        {
            var g = s?.Geometry;
            if (g == null || !g.IsValid)
                return;
            target[0] = RosFrame.ToUnity(g.Base).ToVector3();
            for (int i = 0; i < 6; i++)
            {
                target[i + 1] = RosFrame.ToUnity(g.Joints[i]).ToVector3();
                axisDir[i] = RosFrame.ToUnity(g.Axes[i]).ToVector3().normalized;
                double? risk = s.JointRisk != null && s.JointRisk.Length == 6 ? s.JointRisk[i] : (double?)null;
                Paint(joints[i].GetComponent<Renderer>(), ViewText.RiskColor(risk).ToColor());
            }
            if (!hasPose)
            {
                System.Array.Copy(target, shown, 7);
                hasPose = true;
                SetVisible(true);
            }
        }

        void Update()
        {
            if (!hasPose)
                return;
            float k = smoothing <= 0 ? 1f : 1f - Mathf.Exp(-smoothing * Time.deltaTime);
            for (int i = 0; i < 7; i++)
                shown[i] = Vector3.Lerp(shown[i], target[i], k);

            baseBlock.localPosition = shown[0] - new Vector3(0, 0.01f, 0);
            for (int i = 0; i < 6; i++)
            {
                joints[i].localPosition = shown[i + 1];
                joints[i].localScale = Vector3.one * jointRadius * 2;
                Stretch(links[i], shown[i], shown[i + 1], linkRadius);
                Vector3 c = shown[i + 1];
                Stretch(axes[i], c - axisDir[i] * axisLength * 0.5f, c + axisDir[i] * axisLength * 0.5f, linkRadius * 0.35f);
            }
        }

        /// 기본 Cylinder(높이 2, y 축)를 a→b 막대로
        static void Stretch(Transform t, Vector3 a, Vector3 b, float radius)
        {
            Vector3 d = b - a;
            float len = d.magnitude;
            t.gameObject.SetActive(len > 1e-4f);
            if (len <= 1e-4f)
                return;
            t.localPosition = (a + b) * 0.5f;
            t.localRotation = Quaternion.FromToRotation(Vector3.up, d / len);
            t.localScale = new Vector3(radius * 2, len * 0.5f, radius * 2);
        }
    }

    static class CoreToUnity
    {
        public static Vector3 ToVector3(this Vec3 v) => new Vector3((float)v.X, (float)v.Y, (float)v.Z);
        public static Quaternion ToQuaternion(this Quat q) => new Quaternion((float)q.X, (float)q.Y, (float)q.Z, (float)q.W);
        public static Color ToColor(this Rgb c, float a = 1f) => new Color(c.R, c.G, c.B, a);
    }
}
