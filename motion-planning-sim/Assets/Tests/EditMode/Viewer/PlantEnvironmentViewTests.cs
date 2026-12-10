using MotionPlanningSim.ROS;
using MotionPlanningSim.Viewer;
using Newtonsoft.Json.Linq;
using NUnit.Framework;
using UnityEditor.SceneManagement;
using UnityEngine;

namespace MotionPlanningSim.Tests.Viewer
{
    /// <summary>Campaign revision Task 8: the scenario boxes of a Hello, tilted ones included (design 5.3).</summary>
    public sealed class PlantEnvironmentViewTests
    {
        static PlantEnvironmentView NewView()
        {
            EditorSceneManager.NewScene(NewSceneSetup.EmptyScene, NewSceneMode.Single);
            return new GameObject("env").AddComponent<PlantEnvironmentView>();
        }

        // tilt_beam_nav's beam as the backend sends it: rpy = [roll, pitch, yaw] beside the yaw, only on a tilted box
        const string Tilted =
            "{\"scenario\":\"s\",\"boxes\":[" +
            "{\"name\":\"sloped_beam\",\"center\":[-6.0,1.3,1.081],\"size\":[0.2,1.78,0.2],\"yaw\":0.0,\"rpy\":[0.45,0.0,0.0]}," +
            "{\"name\":\"turned\",\"center\":[1,2,0.5],\"size\":[0.4,0.6,1.0],\"yaw\":0.5,\"rpy\":[0.2,-0.1,0.5]}," +
            "{\"name\":\"crate\",\"center\":[3,2,0.5],\"size\":[0.4,0.6,1.0],\"yaw\":0.5}]}";

        [Test]
        public void ATiltedHelloBoxIsDrawnTilted()
        {
            var env = NewView();
            env.ApplySession(JObject.Parse(Tilted));
            var beam = env.transform.Find("box/sloped_beam");
            Assert.IsNotNull(beam);
            Assert.Less(Vector3.Distance(RosMapPose.ToUnityPosition(-6.0, 1.3, 1.081f), beam.position), 1e-5f, "about its centre");
            Assert.Less(Vector3.Distance(new Vector3(1.78f, 0.2f, 0.2f), beam.localScale), 1e-5f);
            Assert.Less(Quaternion.Angle(RosMapPose.ToUnityRotation(0.45, 0.0, 0.0), beam.rotation), 0.01f);
            // the beam's south end (ROS -y, Unity +x) is the low one: 0.89 m along the beam, sin(0.45) down
            var south = beam.TransformPoint(new Vector3(0.5f, 0f, 0f));
            Assert.AreEqual(1.081f - 0.89f * Mathf.Sin(0.45f), south.y, 1e-4f);
            var turned = env.transform.Find("box/turned");
            Assert.Less(Quaternion.Angle(RosMapPose.ToUnityRotation(0.2, -0.1, 0.5), turned.rotation), 0.01f);
        }

        [Test]
        public void ABoxWithANullOrShortRpyIsDrawnByItsYaw()
        {
            // the second whole-branch review's M4: rpy is three angles or it is not read (a short array threw while
            // the session was being applied); view_run.py does the same
            var env = NewView();
            env.ApplySession(JObject.Parse(
                "{\"scenario\":\"s\",\"boxes\":[" +
                "{\"name\":\"short\",\"center\":[1,2,0.5],\"size\":[0.4,0.6,1.0],\"yaw\":0.5,\"rpy\":[0.2,-0.1]}," +
                "{\"name\":\"none\",\"center\":[3,2,0.5],\"size\":[0.4,0.6,1.0],\"yaw\":0.5,\"rpy\":null}]}"));
            foreach (var name in new[] { "short", "none" })
                Assert.Less(Quaternion.Angle(RosMapPose.ToUnityRotation(0.5), env.transform.Find("box/" + name).rotation), 1e-4f, name);
        }

        [Test]
        public void AHelloBoxWithoutRpyIsDrawnAsBefore()
        {
            var env = NewView();
            env.ApplySession(JObject.Parse(Tilted));
            var crate = env.transform.Find("box/crate");
            Assert.Less(Quaternion.Angle(RosMapPose.ToUnityRotation(0.5), crate.rotation), 1e-4f);
            Assert.Less(Vector3.Distance(RosMapPose.ToUnityPosition(3, 2, 0.5f), crate.position), 1e-5f);
        }

        [Test]
        public void ScenarioBoxesShareOneMaterial()
        {
            // one distinct material for the scenario's boxes (design 5.3); the movers and the reserved bodies keep theirs
            var env = NewView();
            var material = new Material(Shader.Find("HDRP/Lit")) { name = "boxes" };
            env.BoxMaterial = material;
            env.ApplySession(JObject.Parse(Tilted.TrimEnd('}') + ",\"movers\":[{\"name\":\"worker\",\"size\":[0.5,0.6,1.8]}]}"));
            foreach (var name in new[] { "sloped_beam", "turned", "crate" })
                Assert.AreSame(material, env.transform.Find("box/" + name).GetComponent<MeshRenderer>().sharedMaterial, name);
            Assert.AreNotSame(material, env.transform.Find("mover/worker").GetComponent<MeshRenderer>().sharedMaterial);
            foreach (var c in env.GetComponentsInChildren<Collider>(true)) Assert.Fail("a collider on " + c.name);
            Object.DestroyImmediate(material);
        }

        [Test]
        public void WithoutABoxMaterialTheBoxesKeepThePrimitivesOwn()
        {
            var env = NewView();
            env.ApplySession(JObject.Parse(Tilted));
            Assert.IsNotNull(env.transform.Find("box/crate").GetComponent<MeshRenderer>().sharedMaterial);
        }
    }
}
