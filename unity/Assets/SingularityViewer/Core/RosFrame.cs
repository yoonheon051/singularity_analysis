// ROS 좌표계 ↔ Unity 좌표계
// ROS (REP-103): 오른손, x 앞 · y 왼쪽 · z 위
// Unity:         왼손,   x 오른쪽 · y 위 · z 앞
// → Unity(x, y, z) = (-ROS.y, ROS.z, ROS.x).  회전은 손잡이가 바뀌므로 각도 부호도 뒤집힌다.
// (Unity Robotics ROS-TCP-Connector 의 FLU 변환과 같은 규칙)
namespace SingularityViewer.Core
{
    public readonly struct Vec3
    {
        public readonly double X, Y, Z;
        public Vec3(double x, double y, double z) { X = x; Y = y; Z = z; }
        public override string ToString() => $"({X:0.###}, {Y:0.###}, {Z:0.###})";
    }

    public readonly struct Quat
    {
        public readonly double X, Y, Z, W;
        public Quat(double x, double y, double z, double w) { X = x; Y = y; Z = z; W = w; }
    }

    public static class RosFrame
    {
        public static Vec3 ToUnity(double rosX, double rosY, double rosZ) => new Vec3(-rosY, rosZ, rosX);

        /// [x, y, z] 배열 (status JSON 의 좌표) → Unity 좌표
        public static Vec3 ToUnity(double[] ros) => ToUnity(ros[0], ros[1], ros[2]);

        public static Quat ToUnity(double rosX, double rosY, double rosZ, double rosW)
            => new Quat(-rosY, rosZ, rosX, -rosW);
    }
}
