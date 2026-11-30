using UnityEngine;
namespace MakemitAGA.ActiveRagdollLab.Physics
{
    internal static class FootBoxGeometry
    {
        internal const float ProbeSizeFraction=.40f, ProbeLiftMeters=.080f, ProbeBelowMeters=.250f;
        internal const float SupportPlaneToleranceMeters = .0002f;
        internal const float GroundGoalUprightConeDegrees = 30f;
        // Full Box support function. center/half are scaled local offsets FROM the ankle.
        // Equivalent to all eight vertices, including a nonzero collider center and ankle anchor.
        internal static float Minimum(Vector3 ankle, Quaternion rotation, Vector3 center, Vector3 half)
        {
            Vector3 x = rotation * Vector3.right, y = rotation * Vector3.up, z = rotation * Vector3.forward;
            return (ankle + rotation * center).y - Mathf.Abs(x.y) * half.x - Mathf.Abs(y.y) * half.y - Mathf.Abs(z.y) * half.z;
        }
        internal struct PlanarFootprint
        {
            private bool _known;
            private float _offsetX, _offsetZ, _extentX, _extentZ, _floorHalfX, _floorHalfZ;
            internal PlanarFootprint(Vector3 offset, float extentX, float extentZ, Vector3 floorHalf)
            {
                _known=true; _offsetX=offset.x; _offsetZ=offset.z; _extentX=extentX; _extentZ=extentZ;
                _floorHalfX=floorHalf.x; _floorHalfZ=floorHalf.z;
            }

            internal bool ContainsShift(Vector3 shift) => _known &&
                Mathf.Abs(_offsetX+shift.x)+_extentX<=_floorHalfX &&
                Mathf.Abs(_offsetZ+shift.z)+_extentZ<=_floorHalfZ;
        }

        internal static bool Inside(Vector3 ankle, Quaternion rotation, Vector3 center, Vector3 half, Vector3 floorCenter, Vector3 floorHalf) =>
            Footprint(ankle,rotation,center,half,floorCenter,floorHalf).ContainsShift(Vector3.zero);

        internal static PlanarFootprint Footprint(Vector3 ankle,Quaternion rotation,Vector3 center,Vector3 half,Vector3 floorCenter,Vector3 floorHalf)
        {
            Vector3 p = ankle + rotation * center;
            Vector3 x = rotation * Vector3.right, y = rotation * Vector3.up, z = rotation * Vector3.forward;
            float ex = Mathf.Abs(x.x) * half.x + Mathf.Abs(y.x) * half.y + Mathf.Abs(z.x) * half.z;
            float ez = Mathf.Abs(x.z) * half.x + Mathf.Abs(y.z) * half.y + Mathf.Abs(z.z) * half.z;
            return new PlanarFootprint(p-floorCenter,ex,ez,floorHalf);
        }
    }
}
