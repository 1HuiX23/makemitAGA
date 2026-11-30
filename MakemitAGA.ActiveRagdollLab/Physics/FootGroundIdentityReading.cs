using System;
using System.Text;
using System.Globalization;

namespace MakemitAGA.ActiveRagdollLab.Physics
{
    // The native decision and its stop-time explanation use exactly the same five-probe reading.
    internal struct FootGroundIdentityReading
    {
        internal const float MinDot = .90f, MaxCenter = .025f, MaxSpread = .025f;
        [Flags]
        internal enum Reject : byte { None = 0, HitCount = 1, DifferentSurfaces = 2, NoCollider = 4, Dynamic = 8, Normal = 16, Center = 32, Spread = 64 }
        internal bool Observed;
        internal int Collider;
        internal float Center, Spread, Normal;
        internal Reject Reasons;
        internal bool Qualified => Observed && Reasons == Reject.None;

        internal static FootGroundIdentityReading Read(int hits, bool same, int collider, bool attachedBody,
            float normal, float center, float spread)
        {
            var reasons = Reject.None;
            if (hits != 5) reasons |= Reject.HitCount;
            if (!same) reasons |= Reject.DifferentSurfaces;
            if (collider == 0) reasons |= Reject.NoCollider;
            if (attachedBody) reasons |= Reject.Dynamic;
            if (!(normal >= MinDot)) reasons |= Reject.Normal;
            if (!float.IsFinite(center) || Math.Abs(center) > MaxCenter) reasons |= Reject.Center;
            if (!(spread <= MaxSpread)) reasons |= Reject.Spread;
            return new FootGroundIdentityReading { Observed = true, Collider = collider, Center = center,
                Spread = spread, Normal = normal, Reasons = reasons };
        }

        internal void Append(StringBuilder b, int floor)
        {
            b.Append("/identityReasons=");
            if (!Observed) { b.Append("Unavailable"); return; }
            b.Append(Reasons).Append("/probeOnSelected=").Append(Collider != 0 && Collider == floor ? 1 : 0)
                .Append("/centerMm-spreadMm-minNormalDot=").Append(Number(Center * 1000f)).Append('|')
                .Append(Number(Spread * 1000f)).Append('|').Append(Number(Normal));
        }
        private static string Number(float value) => float.IsFinite(value) ? value.ToString("G7", CultureInfo.InvariantCulture) : "NA";
    }
}
