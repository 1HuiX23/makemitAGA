using System;
using UnityEngine;

namespace MakemitAGA.ActiveRagdollLab.Physics
{
    // A point on the native box in collider coordinates. World half-axes include
    // the measured transform at each endpoint, including any scale change.
    internal struct HandoffMaterial
    {
        internal enum Reason { NoNext, Clock, Geometry, Collider, Shape, Transform, CaptureFault, Measured }
        internal int Collider;
        internal bool Fault;
        internal Vector3 LocalCenter, LocalHalf, Center, X, Y, Z;
        private bool Valid => HipPointPairMobility.V(LocalCenter) && HipPointPairMobility.V(LocalHalf) &&
            LocalHalf.x > 0f && LocalHalf.y > 0f && LocalHalf.z > 0f && HipPointPairMobility.V(Center) &&
            HipPointPairMobility.V(X) && HipPointPairMobility.V(Y) && HipPointPairMobility.V(Z) &&
            VolumeValid();
        private bool VolumeValid()
        {
            float volume = Vector3.Dot(X,Vector3.Cross(Y,Z));
            return float.IsFinite(volume) && volume > 0f;
        }
        private static bool Equal(Vector3 a, Vector3 b) => a.x == b.x && a.y == b.y && a.z == b.z;

        internal Reason Follow(in HandoffMaterial next, out float distance)
        {
            distance = float.NaN;
            if (Fault || next.Fault) return Reason.CaptureFault;
            if (Collider == 0 || next.Collider != Collider) return Reason.Collider;
            if (!Valid || !next.Valid) return Reason.Transform;
            if (!Equal(LocalCenter, next.LocalCenter) || !Equal(LocalHalf, next.LocalHalf)) return Reason.Shape;
            // Zero component selects the center of a tied face or edge. Keep these
            // three local coordinates even if a different corner is lowest at N+1.
            var travel = next.Center - Center - (next.X - X) * Math.Sign(X.y) -
                (next.Y - Y) * Math.Sign(Y.y) - (next.Z - Z) * Math.Sign(Z.y);
            distance = FootTransitionSource.Planar(travel).magnitude;
            return float.IsFinite(distance) ? Reason.Measured : Reason.Transform;
        }
    }
}
