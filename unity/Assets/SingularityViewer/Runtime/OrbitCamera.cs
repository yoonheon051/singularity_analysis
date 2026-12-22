// 마우스로 카메라 돌리기: 오른쪽 버튼 끌기 = 회전, 가운데 버튼 끌기 = 이동, 휠 = 확대·축소, F = 처음 시점
// (이전 입력 방식 UnityEngine.Input 사용. 새 Input System 패키지를 넣었다면 Player Settings 의 Active Input Handling 을 Both 로)
using UnityEngine;

namespace SingularityViewer
{
    public class OrbitCamera : MonoBehaviour
    {
        public Vector3 target = new Vector3(0, 0.5f, 0);
        public float distance = 2.2f;
        public float yaw = -135f;     // 로봇 앞쪽 비스듬히
        public float pitch = 25f;
        public float rotateSpeed = 4f;
        public float panSpeed = 0.002f;

        Vector3 target0;
        float distance0, yaw0, pitch0;

        void Start()
        {
            target0 = target; distance0 = distance; yaw0 = yaw; pitch0 = pitch;
            Apply();
        }

        void LateUpdate()
        {
            if (Input.GetMouseButton(1))
            {
                yaw += Input.GetAxis("Mouse X") * rotateSpeed;
                pitch = Mathf.Clamp(pitch - Input.GetAxis("Mouse Y") * rotateSpeed, -10f, 89f);
            }
            if (Input.GetMouseButton(2))
            {
                var t = transform;
                target -= (t.right * Input.GetAxis("Mouse X") + t.up * Input.GetAxis("Mouse Y")) * panSpeed * distance * 50f;
            }
            float wheel = Input.mouseScrollDelta.y;
            if (Mathf.Abs(wheel) > 0.01f)
                distance = Mathf.Clamp(distance * Mathf.Pow(0.9f, wheel), 0.3f, 10f);
            if (Input.GetKeyDown(KeyCode.F))
            {
                target = target0; distance = distance0; yaw = yaw0; pitch = pitch0;
            }
            Apply();
        }

        void Apply()
        {
            var rot = Quaternion.Euler(pitch, yaw, 0);
            transform.position = target - rot * Vector3.forward * distance;
            transform.rotation = rot;
        }
    }
}
