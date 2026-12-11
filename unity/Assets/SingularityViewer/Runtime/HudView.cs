// 화면 왼쪽 위 정보 패널 + 관절 이름표 (IMGUI: 추가 패키지 없이 돈다)
// 웹 대시보드의 카드와 같은 내용: 연결 상태, 위험 단계, 특이점 종류, 지표, 종류별 물리량·도달 예상 시간·벗어나는 방향
using SingularityViewer.Core;
using UnityEngine;

namespace SingularityViewer
{
    public class HudView : MonoBehaviour
    {
        public ViewerController viewer;
        public ArmView arm;
        public Camera cam;
        public bool showJointLabels = true;

        static readonly string[] Kinds = { "wrist", "elbow", "shoulder" };
        string urlField;
        GUIStyle box, title, label, small, badge;
        Texture2D white;

        void Start()
        {
            if (cam == null) cam = Camera.main;
            urlField = viewer != null ? viewer.Client.url : "";
        }

        void Styles()
        {
            if (box != null)
                return;
            white = Texture2D.whiteTexture;
            box = new GUIStyle(GUI.skin.box) { padding = new RectOffset(12, 12, 10, 10), alignment = TextAnchor.UpperLeft };
            title = new GUIStyle(GUI.skin.label) { fontSize = 18, fontStyle = FontStyle.Bold };
            label = new GUIStyle(GUI.skin.label) { fontSize = 14, richText = true };
            small = new GUIStyle(GUI.skin.label) { fontSize = 12, richText = true };
            badge = new GUIStyle(GUI.skin.label) { fontSize = 16, fontStyle = FontStyle.Bold, alignment = TextAnchor.MiddleCenter };
            badge.normal.textColor = Color.white;
        }

        void OnGUI()
        {
            if (viewer == null)
                return;
            Styles();
            var s = viewer.Latest;
            bool stale = viewer.IsStale;

            GUILayout.BeginArea(new Rect(12, 12, 360, Screen.height - 24));
            GUILayout.BeginVertical(box);
            GUILayout.Label("M0609 특이점 뷰어", title);
            Connection();
            GUILayout.Space(6);

            if (s == null || stale)
            {
                GUILayout.Label(s == null ? "아직 분석 결과를 받지 못했어요.\nROS 쪽에서 analysis.launch.py 를 dashboard:=true 로 켰는지 확인하세요."
                                          : "새 분석 결과가 끊겼어요 (마지막 값을 보여 주는 중).", small);
            }
            if (s != null)
                Status(s, stale);
            GUILayout.EndVertical();
            GUILayout.EndArea();

            if (showJointLabels && s != null && arm != null && arm.HasPose && cam != null)
                JointLabels(s);
        }

        void Connection()
        {
            var c = viewer.Client;
            string state = c.Current == RosbridgeClient.State.Connected ? "<color=#3c3>● 연결됨</color>"
                : c.Current == RosbridgeClient.State.Connecting ? "<color=#cc3>● 연결 중…</color>" : "<color=#c33>● 끊김</color>";
            GUILayout.Label($"{state}  받은 메시지 {c.ReceivedCount}", small);
            GUILayout.BeginHorizontal();
            urlField = GUILayout.TextField(urlField ?? "", GUILayout.MinWidth(230));
            if (GUILayout.Button("다시 연결", GUILayout.Width(80)))
                c.Reconnect(urlField.Trim());
            GUILayout.EndHorizontal();
            if (c.Current != RosbridgeClient.State.Connected && !string.IsNullOrEmpty(c.LastError))
                GUILayout.Label($"<color=#c66>{c.LastError}</color>", small);
        }

        void Status(SingularityStatus s, bool stale)
        {
            var levelColor = ViewText.LevelColor(s.Level).ToColor(stale ? 0.5f : 1f);
            Rect r = GUILayoutUtility.GetRect(10, 34, GUILayout.ExpandWidth(true));
            var old = GUI.color;
            GUI.color = levelColor;
            GUI.DrawTexture(r, white);
            GUI.color = old;
            string risk = s.Risk == null ? "" : $"  {s.Risk.Value * 100:0}%";
            GUI.Label(r, $"{ViewText.LevelName(s.Level)}{risk}", badge);

            GUILayout.Space(4);
            GUILayout.Label($"특이점 종류: <b>{ViewText.TypeName(s.Type)}</b>", label);
            GUILayout.Label($"가동성 w = {ViewText.Number(s.Manipulability)}   조건수 = {ViewText.Number(s.ConditionNumber, "0.0")}", small);

            foreach (var kind in Kinds)
            {
                var k = s.Kind(kind);
                if (k == null)
                    continue;
                GUILayout.Space(4);
                string hex = ColorUtility.ToHtmlStringRGB(ViewText.RiskColor(k.Proximity).ToColor());
                GUILayout.Label($"<color=#{hex}>■</color> <b>{ViewText.KindName(kind)}</b>  {ViewText.Value(k.Value, k.Unit)}"
                                + $"  (임계 {ViewText.Value(k.ValueLimit, k.Unit)}, 근접도 {k.Proximity * 100:0}%)", label);
                Rect bar = GUILayoutUtility.GetRect(10, 6, GUILayout.ExpandWidth(true));
                GUI.color = new Color(1, 1, 1, 0.15f);
                GUI.DrawTexture(bar, white);
                GUI.color = ViewText.RiskColor(k.Proximity).ToColor();
                GUI.DrawTexture(new Rect(bar.x, bar.y, bar.width * Mathf.Clamp01((float)k.Proximity), bar.height), white);
                GUI.color = old;
                if (k.Eta != null || k.Escape != null)
                    GUILayout.Label($"   도달 예상 {ViewText.Eta(k.Eta)} · 벗어나려면 {ViewText.Escape(k.Escape)}", small);
            }

            if (s.Q != null && s.Q.Length == 6)
            {
                GUILayout.Space(6);
                var q = s.Q;
                GUILayout.Label("관절각(°): " + string.Join("  ", System.Array.ConvertAll(q, v => (v * Mathf.Rad2Deg).ToString("0.0"))), small);
            }
        }

        void JointLabels(SingularityStatus s)
        {
            for (int i = 0; i < 6; i++)
            {
                Vector3 world = arm.transform.TransformPoint(arm.JointPosition(i));
                Vector3 sp = cam.WorldToScreenPoint(world);
                if (sp.z <= 0)
                    continue;
                double? risk = s.JointRisk != null && s.JointRisk.Length == 6 ? s.JointRisk[i] : (double?)null;
                double? eta = s.JointEta != null && s.JointEta.Length == 6 ? s.JointEta[i] : null;
                string text = $"J{i + 1}" + (risk != null && risk > 0 ? $" {risk.Value * 100:0}%" : "") + (eta != null ? $" · {ViewText.Eta(eta)}" : "");
                var rect = new Rect(sp.x + 14, Screen.height - sp.y - 10, 140, 20);
                GUI.Label(new Rect(rect.x + 1, rect.y + 1, rect.width, rect.height), $"<color=#000a>{text}</color>", small);
                GUI.Label(rect, $"<color=#fff>{text}</color>", small);
            }
        }
    }
}
