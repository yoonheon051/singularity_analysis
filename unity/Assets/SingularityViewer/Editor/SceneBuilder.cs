// 메뉴 Singularity → Build Viewer Scene: 뷰어 장면(Assets/Scenes/SingularityViewer.unity)과 재질을 만든다.
// 장면 파일을 손으로 만들지 않고 코드로 만들어서, 저장소에는 스크립트만 두면 된다.
// 명령줄: Unity -batchmode -quit -projectPath unity -executeMethod SingularityViewer.EditorTools.SceneBuilder.Build
using System.IO;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;
using UnityEngine.Rendering;

namespace SingularityViewer.EditorTools
{
    public static class SceneBuilder
    {
        const string ScenePath = "Assets/Scenes/SingularityViewer.unity";
        const string MatDir = "Assets/SingularityViewer/Materials";

        [MenuItem("Singularity/Build Viewer Scene")]
        public static void Build()
        {
            Directory.CreateDirectory(MatDir);
            Directory.CreateDirectory(Path.GetDirectoryName(ScenePath));
            AssetDatabase.Refresh();   // 새 폴더를 에셋 데이터베이스에 알려야 그 안에 에셋을 만들 수 있음
            var opaque = MakeMaterial("Arm", false);
            var glass = MakeMaterial("Ellipsoid", true);

            var scene = EditorSceneManager.NewScene(NewSceneSetup.DefaultGameObjects, NewSceneMode.Single);

            var camGo = Camera.main != null ? Camera.main.gameObject : new GameObject("Main Camera", typeof(Camera));
            camGo.tag = "MainCamera";
            var cam = camGo.GetComponent<Camera>();
            cam.clearFlags = CameraClearFlags.SolidColor;
            cam.backgroundColor = new Color(0.11f, 0.12f, 0.14f);
            cam.nearClipPlane = 0.02f;
            camGo.AddComponent<OrbitCamera>();

            var floor = GameObject.CreatePrimitive(PrimitiveType.Plane);
            floor.name = "Floor";
            floor.transform.localScale = new Vector3(0.3f, 1, 0.3f);   // 3 m × 3 m
            var floorMat = MakeMaterial("Floor", false);
            floorMat.color = new Color(0.22f, 0.23f, 0.26f);
            floor.GetComponent<Renderer>().sharedMaterial = floorMat;

            var robot = new GameObject("Robot (ROS base_link)");
            var arm = robot.AddComponent<ArmView>();
            arm.material = opaque;
            var ell = new GameObject("Ellipsoids").AddComponent<EllipsoidView>();
            ell.transform.SetParent(robot.transform, false);
            ell.material = glass;

            var ros = new GameObject("Rosbridge");
            ros.AddComponent<RosbridgeClient>();
            var viewer = ros.AddComponent<ViewerController>();
            viewer.arm = arm;
            viewer.ellipsoids = ell;
            var hud = ros.AddComponent<HudView>();
            hud.viewer = viewer;
            hud.arm = arm;
            hud.cam = cam;

            EditorSceneManager.SaveScene(scene, ScenePath);
            EditorBuildSettings.scenes = new[] { new EditorBuildSettingsScene(ScenePath, true) };
            PlayerSettings.runInBackground = true;   // 창이 뒤에 있어도 계속 받기
            AssetDatabase.SaveAssets();
            Debug.Log($"뷰어 장면을 만들었어요: {ScenePath}");
        }

        /// 기본 렌더 파이프라인(Standard 셰이더) 재질. transparent 면 반투명으로
        static Material MakeMaterial(string name, bool transparent)
        {
            string path = $"{MatDir}/{name}.mat";
            var m = AssetDatabase.LoadAssetAtPath<Material>(path);
            if (m == null)
            {
                m = new Material(Shader.Find("Standard"));
                AssetDatabase.CreateAsset(m, path);
            }
            m.SetFloat("_Glossiness", 0.35f);
            if (transparent)
            {
                // Standard 셰이더를 Fade 모드로 (인스펙터에서 Rendering Mode = Fade 를 고른 것과 같음)
                m.SetFloat("_Mode", 2);
                m.SetInt("_SrcBlend", (int)BlendMode.SrcAlpha);
                m.SetInt("_DstBlend", (int)BlendMode.OneMinusSrcAlpha);
                m.SetInt("_ZWrite", 0);
                m.DisableKeyword("_ALPHATEST_ON");
                m.EnableKeyword("_ALPHABLEND_ON");
                m.DisableKeyword("_ALPHAPREMULTIPLY_ON");
                m.renderQueue = (int)RenderQueue.Transparent;
            }
            EditorUtility.SetDirty(m);
            return m;
        }
    }
}
