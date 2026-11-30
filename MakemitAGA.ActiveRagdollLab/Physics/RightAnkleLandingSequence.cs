using UnityEngine;

namespace MakemitAGA.ActiveRagdollLab.Physics
{
    // Shared bounded tether receipt and quarter/half/full fractions from the original right-ankle replay.
    internal sealed partial class RightAnkleLandingSequence
    {
        internal const int Count = 3;
        internal static float Fraction(int i) => (1 << i) * .25f;
        internal struct Tether
        {
            internal Vector3 Raw;
            internal int IssuedLocal;
            internal Vector3 VerticalTerms;
            internal float BaselineAppliedY;
            internal float SelectedCap, BaseCap, Kp, Kd, HardGap;
        }
    }
}
