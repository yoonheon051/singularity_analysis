// 화면에 보여 줄 색·글자 (웹 대시보드 dashboard/index.html 과 같은 기준)
using System.Globalization;

namespace SingularityViewer.Core
{
    public readonly struct Rgb
    {
        public readonly float R, G, B;
        public Rgb(float r, float g, float b) { R = r; G = g; B = b; }
    }

    public static class ViewText
    {
        public static readonly Rgb Safe = new Rgb(0.20f, 0.75f, 0.35f);
        public static readonly Rgb Caution = new Rgb(0.95f, 0.75f, 0.15f);
        public static readonly Rgb Danger = new Rgb(0.90f, 0.22f, 0.20f);
        public static readonly Rgb Unknown = new Rgb(0.55f, 0.55f, 0.58f);

        /// 위험도 0~1 → 초록 → 노랑 → 빨강. 모르면 회색
        public static Rgb RiskColor(double? risk)
        {
            if (risk == null || double.IsNaN(risk.Value))
                return Unknown;
            double r = risk.Value < 0 ? 0 : risk.Value > 1 ? 1 : risk.Value;
            return r < 0.5 ? Lerp(Safe, Caution, r * 2) : Lerp(Caution, Danger, (r - 0.5) * 2);
        }

        public static Rgb LevelColor(string level)
            => level == "safe" ? Safe : level == "caution" ? Caution : level == "danger" ? Danger : Unknown;

        public static string LevelName(string level)
            => level == "safe" ? "안전" : level == "caution" ? "주의" : level == "danger" ? "특이점 근처" : "-";

        public static string KindName(string kind)
            => kind == "wrist" ? "손목" : kind == "elbow" ? "팔꿈치" : kind == "shoulder" ? "어깨" : kind ?? "-";

        /// 'wrist+elbow' → '손목+팔꿈치', 'normal' → '정상'
        public static string TypeName(string type)
        {
            if (string.IsNullOrEmpty(type))
                return "-";
            if (type == "normal")
                return "정상";
            var parts = type.Split('+');
            for (int i = 0; i < parts.Length; i++)
                parts[i] = KindName(parts[i]);
            return string.Join("+", parts);
        }

        /// 20.3 deg → '20.3°', 4.1 cm → '4.1 cm'
        public static string Value(double? v, string unit)
        {
            if (v == null)
                return "-";
            string n = v.Value.ToString("0.0", CultureInfo.InvariantCulture);
            return unit == "deg" ? n + "°" : n + " " + unit;
        }

        public static string Eta(double? sec)
            => sec == null ? "-" : sec.Value.ToString("0.0", CultureInfo.InvariantCulture) + "초";

        public static string Escape(EscapeHint e)
            => e == null ? "-" : $"J{e.Joint} {(e.Direction > 0 ? "+" : "−")} 방향";

        public static string Number(double? v, string format = "0.0000")
            => v == null ? "∞" : v.Value.ToString(format, CultureInfo.InvariantCulture);

        static Rgb Lerp(Rgb a, Rgb b, double t)
            => new Rgb((float)(a.R + (b.R - a.R) * t), (float)(a.G + (b.G - a.G) * t), (float)(a.B + (b.B - a.B) * t));
    }
}
