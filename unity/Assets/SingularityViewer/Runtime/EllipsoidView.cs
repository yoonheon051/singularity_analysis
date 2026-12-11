// /manipulability_ellipsoid (MarkerArray) 의 가동성 타원체를 반투명 구로 그린다 (RViz 와 같은 모양·색)
using System.Collections.Generic;
using SingularityViewer.Core;
using UnityEngine;

namespace SingularityViewer
{
    public class EllipsoidView : MonoBehaviour
    {
        public Material material;   // 반투명 재질 (SceneBuilder 가 넣어 줌)

        readonly Dictionary<string, Renderer> shapes = new Dictionary<string, Renderer>();
        MaterialPropertyBlock mpb;

        void Awake() => mpb = new MaterialPropertyBlock();

        public void Apply(List<Ellipsoid> list)
        {
            foreach (var e in list)
            {
                string key = e.Ns + "/" + e.Id;
                if (e.DeleteAll)
                {
                    foreach (var r in shapes.Values) r.gameObject.SetActive(false);
                    continue;
                }
                if (e.Delete)
                {
                    if (shapes.TryGetValue(key, out var r)) r.gameObject.SetActive(false);
                    continue;
                }
                if (!shapes.TryGetValue(key, out var shape))
                {
                    var go = GameObject.CreatePrimitive(PrimitiveType.Sphere);
                    go.name = "ellipsoid_" + key.Replace('/', '_');
                    Destroy(go.GetComponent<Collider>());
                    go.transform.SetParent(transform, false);
                    shape = go.GetComponent<Renderer>();
                    if (material != null) shape.sharedMaterial = material;
                    shapes[key] = shape;
                }
                var t = shape.transform;
                shape.gameObject.SetActive(true);
                t.localPosition = RosFrame.ToUnity(e.Position.X, e.Position.Y, e.Position.Z).ToVector3();
                t.localRotation = RosFrame.ToUnity(e.Orientation.X, e.Orientation.Y, e.Orientation.Z, e.Orientation.W).ToQuaternion();
                // 마커의 x·y·z 축 지름 → Unity 로컬 축: 회전이 ROS 축을 Unity 축(-y, z, x)으로 옮기므로 같은 순서로 바꿈
                t.localScale = new Vector3((float)e.Scale.Y, (float)e.Scale.Z, (float)e.Scale.X);
                shape.GetPropertyBlock(mpb);
                var c = new Color((float)e.R, (float)e.G, (float)e.B, (float)e.A);
                mpb.SetColor("_Color", c);
                mpb.SetColor("_BaseColor", c);
                shape.SetPropertyBlock(mpb);
            }
        }
    }
}
