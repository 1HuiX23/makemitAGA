using UnityEngine;
using Height = MakemitAGA.ActiveRagdollLab.Physics.LeftHandoffHeight;

namespace MakemitAGA.ActiveRagdollLab.Physics
{
    // The live controller and the archived v189 replay share this bounded knee command.
    internal static partial class LeftHandoffBrake
    {
        internal enum Decision { Hold, Brake, BrakeLimited, HorizontalReserve, HorizontalHard }
        internal const float PhysicalAim = .00474f;
        private static float XZ2(Vector3 v) => v.x*v.x+v.z*v.z;
        private static float VerticalRoom(float radius,Vector3 v) => Mathf.Sqrt(Mathf.Max(0f,radius*radius-XZ2(v)));

        // The trigger and its 4.75 mm scoring line stay fixed. Only a triggered,
        // horizontally reachable target spends the extra 0.01 mm of inward clearance.
        internal static Decision ChooseKneeY(Vector3 unbrakedGap,float unbrakedY,float response,
            float low,float high,float aim,out float chosen)
        {
            chosen=unbrakedY;
            float xz=XZ2(unbrakedGap);
            if (xz>StanceLoadAdmission.MaxAnchorMeters*StanceLoadAdmission.MaxAnchorMeters) return Decision.HorizontalHard;
            if (xz>Height.GuardGap*Height.GuardGap) return Decision.HorizontalReserve;
            float guardRoom=VerticalRoom(Height.GuardGap,unbrakedGap);
            if (unbrakedGap.y>=-guardRoom) return Decision.Hold;
            float aimRoom=xz<=aim*aim ? VerticalRoom(aim,unbrakedGap) : guardRoom;
            float wanted=unbrakedY+(unbrakedGap.y+aimRoom)/response;
            chosen=Mathf.Clamp(wanted,low,high);
            return chosen==wanted ? Decision.Brake : Decision.BrakeLimited;
        }
    }
}
