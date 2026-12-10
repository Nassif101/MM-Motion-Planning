using System;
using MotionPlanningSim.ROS;
using NUnit.Framework;
using UnityEngine;
using UnityEngine.TestTools.Utils;

namespace MotionPlanningSim.Tests
{
    public class RosMapPoseTests
    {
        [Test]
        public void OpenFixtureMatchesQualificationPlacement()
        {
            // arm_test_place_open: Unity (0, 0.21, 12), yaw 180 <-> ROS (12, 0, pi).
            Assert.That(RosMapPose.ToUnityPosition(12, 0, 0.21f),
                Is.EqualTo(new Vector3(0, 0.21f, 12)).Using(Vector3EqualityComparer.Instance));
            Assert.That(Quaternion.Angle(RosMapPose.ToUnityRotation(Math.PI), Quaternion.Euler(0, 180, 0)),
                Is.LessThan(1e-3f));
        }

        [Test]
        public void GateFixtureMatchesQualificationPlacement()
        {
            // arm_test_place_gate: Unity (7.725, 0.21, -5.3) <-> ROS (-5.3, -7.725).
            Assert.That(RosMapPose.ToUnityPosition(-5.3, -7.725, 0.21f),
                Is.EqualTo(new Vector3(7.725f, 0.21f, -5.3f)).Using(Vector3EqualityComparer.Instance));
        }

        [TestCase(0.0, 0f, 1f)]
        [TestCase(Math.PI / 2, -1f, 0f)]
        [TestCase(-Math.PI / 2, 1f, 0f)]
        public void ForwardAxisFollowsRosHeading(double yaw, float unityX, float unityZ)
        {
            // ROS heading (cos yaw, sin yaw) maps to Unity (x = -sin yaw, z = cos yaw).
            var forward = RosMapPose.ToUnityRotation(yaw) * Vector3.forward;
            Assert.That(forward, Is.EqualTo(new Vector3(unityX, 0, unityZ)).Using(Vector3EqualityComparer.Instance));
        }

        // Campaign revision Task 8: a tilted scenario box, the ROS rotation Rz(yaw) Ry(pitch) Rx(roll)
        [TestCase(0.0)]
        [TestCase(0.7)]
        [TestCase(-2.0)]
        public void RpyWithZeroRollAndPitchEqualsTheYawRotation(double yaw)
        {
            Assert.That(Quaternion.Angle(RosMapPose.ToUnityRotation(0.0, 0.0, yaw), RosMapPose.ToUnityRotation(yaw)),
                Is.LessThan(1e-4f));
        }

        [Test]
        public void APositivePitchLowersTheForwardEnd()
        {
            // Ry(pitch) turns ROS +x (Unity forward) towards -z
            var forward = RosMapPose.ToUnityRotation(0.0, 0.3, 0.0) * Vector3.forward;
            Assert.That(forward, Is.EqualTo(new Vector3(0, -Mathf.Sin(0.3f), Mathf.Cos(0.3f))).Using(Vector3EqualityComparer.Instance));
        }

        [Test]
        public void APositiveRollLowersTheRightSide()
        {
            // Unity's right is ROS -y, and Rx(roll) lifts ROS +y
            var right = RosMapPose.ToUnityRotation(0.3, 0.0, 0.0) * Vector3.right;
            Assert.That(right, Is.EqualTo(new Vector3(Mathf.Cos(0.3f), -Mathf.Sin(0.3f), 0)).Using(Vector3EqualityComparer.Instance));
        }

        [Test]
        public void TheYawTurnsATiltedBoxAboutTheVertical()
        {
            // Rz(yaw) is applied last: a box rolled 0.3 and turned a quarter left has its low side where the yaw puts
            // ROS -y: ROS -y turned by +90 degrees is ROS +x, Unity forward
            var q = RosMapPose.ToUnityRotation(0.3, 0.0, Math.PI / 2);
            Assert.That(q * Vector3.right, Is.EqualTo(new Vector3(0, -Mathf.Sin(0.3f), Mathf.Cos(0.3f))).Using(Vector3EqualityComparer.Instance));
            Assert.That(Quaternion.Angle(q, RosMapPose.ToUnityRotation(Math.PI / 2) * RosMapPose.ToUnityRotation(0.3, 0.0, 0.0)),
                Is.LessThan(1e-3f));
        }

        [Test]
        public void RejectsNonFinitePoses()
        {
            Assert.Throws<ArgumentOutOfRangeException>(() => RosMapPose.ToUnityPosition(double.NaN, 0, 0.21f));
            Assert.Throws<ArgumentOutOfRangeException>(() => RosMapPose.ToUnityRotation(double.PositiveInfinity));
            Assert.Throws<ArgumentOutOfRangeException>(() => RosMapPose.ToUnityRotation(0.0, double.NaN, 0.0));
        }
    }
}
