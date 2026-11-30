using UnityEngine;

namespace MakemitAGA.ActiveRagdollLab.Physics
{
    // The support-normal PD accelerates both masses. Tangential feedback retains the original gains.
    internal static class KneeSupportNormalFeedback
    {
        internal const float PositionSpring = 400f;
        internal const float VelocityDamper = 40f;

        internal static Vector3 Raw(Vector3 baselineRaw, Vector3 positionError, Vector3 velocityError,
            Vector3 unitNormal, float lowerMass, float upperMass)
        {
            float lowerShare = 1f / (1f + lowerMass / upperMass);
            float relativePd = Vector3.Dot(positionError * PositionSpring + velocityError * VelocityDamper, unitNormal);
            return baselineRaw - Vector3.Dot(baselineRaw, unitNormal) * unitNormal +
                (lowerShare * relativePd) * unitNormal;
        }
    }
}
