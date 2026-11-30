using System;
using UnityEngine;
using Brake = MakemitAGA.ActiveRagdollLab.Physics.LeftLoadedAnkleBrake;
using Rise = MakemitAGA.ActiveRagdollLab.Physics.LeftSupportAnkleRise;

namespace MakemitAGA.ActiveRagdollLab.Physics
{
    // One PRE forecast. Future ground impulses, poses and controller commands are never inputs.
    internal static class LoadedAnklePoint
    {
        internal struct Motion
        {
            internal Vector3 PlanarVelocity;
            internal float RelativeComVy, RelativeLeverVy, LastLowerVy;
        }

        internal readonly struct Path
        {
            internal readonly Vector3 One, Two, Three;
            internal Path(Vector3 one,Vector3 two,Vector3 three) { One=one; Two=two; Three=three; }
            internal Vector3 At(int h) => h==1 ? One : h==2 ? Two : Three;
            internal int FirstGate => One.magnitude>=Brake.Gate ? 1 : Two.magnitude>=Brake.Gate ? 2 :
                Three.magnitude>=Brake.Gate ? 3 : 0;
        }

        internal static bool Measure(in Rise.Solve solved,float dt,out Motion motion)
        {
            motion=default;
            if (!(dt>0f && dt<=.1f) || !solved.PointPairKnown || !float.IsFinite(solved.PostLowerVy) ||
                !float.IsFinite(solved.ComY) || !float.IsFinite(solved.LeverY) ||
                !HipPointPairMobility.V(solved.Before) || !HipPointPairMobility.V(solved.After)) return false;
            var change=solved.After-solved.Before;
            if (MathF.Abs(change.y-(solved.LowerY-solved.FootY))>.00001f ||
                MathF.Abs(change.y-(solved.ComY+solved.LeverY))>.00001f ||
                (solved.Travel.Sampled && !solved.Travel.Closes(solved))) return false;
            motion=new Motion { PlanarVelocity=new Vector3(change.x/dt,0f,change.z/dt),
                RelativeComVy=solved.ComY/dt, RelativeLeverVy=solved.LeverY/dt, LastLowerVy=solved.PostLowerVy };
            return HipPointPairMobility.V(motion.PlanarVelocity) && float.IsFinite(motion.RelativeComVy) && float.IsFinite(motion.RelativeLeverVy);
        }

        // Include both terms even when a descending COM masks a rising ankle lever.
        // This selects a recording interval only. The command-side prediction below keeps their signs.
        internal static bool NearGate(in Motion m,Vector3 ankle,float dt)
        {
            float t=3f*dt;
            float planar=new Vector3(ankle.x,0f,ankle.z).magnitude + t*m.PlanarVelocity.magnitude;
            float y=MathF.Abs(ankle.y)+t*(MathF.Abs(m.RelativeComVy)+MathF.Abs(m.RelativeLeverVy));
            return planar*planar+y*y>=Brake.BufferedTarget*Brake.BufferedTarget;
        }

        internal static bool Forecast(in Motion m,Vector3 ankle,in Brake.Context c,out Path path)
        {
            path=default;
            float dt=c.Frame.Step.Dt;
            if (!c.Commands || !c.Frame.ClockValid || !(dt>0f && dt<=.1f && c.Mass>0f) || !float.IsFinite(c.Mass) ||
                !HipPointPairMobility.V(c.LowerV) || !HipPointPairMobility.V(c.KnownImpulse) ||
                !float.IsFinite(c.LowerDrag) || c.LowerDrag<0f) return false;
            float drag=MathF.Max(0f,1f-c.LowerDrag*dt);
            float lowerVy=c.LowerV.y+c.KnownImpulse.y/c.Mass;
            // Infer the other body's mean COM speed from the last closed interval. Replace
            // the old lower speed with the new issued one once. Later solves only coast.
            float held=m.RelativeComVy-m.LastLowerVy+m.RelativeLeverVy;
            Vector3 position=ankle, one=default, two=default;
            for (int h=1;h<=3;h++)
            {
                lowerVy*=drag;
                position+=dt*(m.PlanarVelocity+Vector3.up*(lowerVy+held));
                if (!HipPointPairMobility.V(position) || !float.IsFinite(position.magnitude)) return false;
                if (h==1) one=position;
                if (h==2) two=position;
            }
            path=new Path(one,two,position);
            return true;
        }
    }
}
