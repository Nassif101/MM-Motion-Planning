using System;
using UnityEngine;

namespace MotionPlanningSim.ROS
{
    /// <summary>
    /// Converts ROS map poses (REP-103: +X forward, +Y left, yaw CCW about +Z; a scenario box's roll and pitch too) to
    /// Unity world poses. The Unity world origin is the ROS <c>map</c> origin (ADR 0001):
    /// ROS X = Unity Z, ROS Y = -Unity X.
    /// </summary>
    public static class RosMapPose
    {
        public static Vector3 ToUnityPosition(double rosX, double rosY, float unityHeight)
        {
            if (!double.IsFinite(rosX) || !double.IsFinite(rosY) || !float.IsFinite(unityHeight))
            {
                throw new ArgumentOutOfRangeException(nameof(rosX), "ROS map pose must be finite.");
            }

            return new Vector3((float)-rosY, unityHeight, (float)rosX);
        }

        /// <summary>Unity rotation whose forward (+Z) axis points along ROS heading <paramref name="rosYaw"/>.</summary>
        public static Quaternion ToUnityRotation(double rosYaw)
        {
            if (!double.IsFinite(rosYaw))
            {
                throw new ArgumentOutOfRangeException(nameof(rosYaw), "ROS yaw must be finite.");
            }

            // Unity yaw is clockwise about +Y viewed from above; ROS yaw is counter-clockwise.
            return Quaternion.Euler(0.0f, (float)(-rosYaw * 180.0 / Math.PI), 0.0f);
        }

        /// <summary>
        /// Unity rotation of the ROS rotation Rz(<paramref name="rosYaw"/>) Ry(<paramref name="rosPitch"/>)
        /// Rx(<paramref name="rosRoll"/>) (a scenario box's roll, pitch, yaw), with ROS x = Unity z, ROS y = -Unity x,
        /// ROS z = Unity y. A positive pitch lowers the forward end, a positive roll the right side (ROS -y).
        /// </summary>
        public static Quaternion ToUnityRotation(double rosRoll, double rosPitch, double rosYaw)
        {
            if (!double.IsFinite(rosRoll) || !double.IsFinite(rosPitch) || !double.IsFinite(rosYaw))
            {
                throw new ArgumentOutOfRangeException(nameof(rosRoll), "ROS roll, pitch and yaw must be finite.");
            }

            double cr = Math.Cos(rosRoll), sr = Math.Sin(rosRoll);
            double cp = Math.Cos(rosPitch), sp = Math.Sin(rosPitch);
            double cy = Math.Cos(rosYaw), sy = Math.Sin(rosYaw);
            // The rotated ROS x and z axes (the first and third columns of Rz Ry Rx), as Unity vectors (-y, z, x).
            var forward = new Vector3((float)-(sy * cp), (float)-sp, (float)(cy * cp));
            var up = new Vector3((float)-(sy * sp * cr - cy * sr), (float)(cp * cr), (float)(cy * sp * cr + sy * sr));
            return Quaternion.LookRotation(forward, up);
        }
    }
}
