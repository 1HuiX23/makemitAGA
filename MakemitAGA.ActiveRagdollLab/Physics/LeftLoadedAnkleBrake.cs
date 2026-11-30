using System;
using UnityEngine;
using Frame = MakemitAGA.ActiveRagdollLab.Physics.LeftReleaseContact.Frame;
using Load = MakemitAGA.ActiveRagdollLab.Physics.LeftHandoffAudit.Load;

namespace MakemitAGA.ActiveRagdollLab.Physics
{
    // Select one bounded amendment to the issued knee COM command, including the
    // original normal reaction on Upper. Native submission belongs to the two force owners.
    internal static partial class LeftLoadedAnkleBrake
    {
        internal const float Gate = FootContactGeometryLimits.AnchorValidityMeters;
        internal const float Target = Gate - .0001f; // 0.10 mm inside the gate in the forecast only.
        internal const float BufferedTarget = .029f; // Three-solve forecast objective, in meters.
        internal enum Status { Missing, Clock, Stance, GroundEvidence, Concurrent, Peer, Hip, Command, NoUpwardSpeed,
            Budget, SpeedLimit, AnkleDirection, KneeLimit, HipLimit, NoUpwardCommand, AnkleNotSeparating, ArmMismatch, Feasible, WithinReserve }

        internal struct Context
        {
            internal Frame Frame;
            internal int Lower, Upper, RightLocal;
            internal bool LeftStrong, HistoryGround, PeerMaskKnown, Concurrent, Commands, PelvisPulse;
            internal RightFirstReadyRescue.Result RightDecision;
            internal Load RightMask;
            internal bool OnPhysicalTrajectory;
            internal LeftHandoffHeight.Peer Right;
            internal LeftHandoffHeight.Hip Hips;
            internal float Mass, UpperMass, LowerDrag, UpperDrag, Cap, KneeLimit, HipLimit;
            internal Vector3 Raw, Issued, KneeImpulse, UpperImpulse, Normal, KnownImpulse, LowerV, FootIssued;
            internal Vector3 Knee, KneeV, Hip, HipV; // Lower minus Upper, Upper minus pelvis.
        }

        internal struct Trial
        {
            internal Status State;
            internal float DownA, Available, VelocityLimit, AnkleNeed, ExtraNormalA;
            internal Vector3 Net, UpperDeltaA;
            internal bool BudgetKnown, AnkleNeedKnown, LimitNormal;
            internal float Ankle1, Ankle2, Ankle3, Knee1, Knee2, Knee3, Hip1, Hip2, Hip3;
        }

        internal static bool PeerKnown(in Context c)
        {
            var peer=c.Right.Foot;
            if (!c.PeerMaskKnown || !peer.Valid || peer.Local!=c.RightLocal || !peer.Step.Matches(c.Frame.Step) ||
                !peer.Source.Matches(c.Frame.Source) || peer.Root!=c.Frame.Root || peer.Floor!=c.Frame.Floor ||
                peer.Body==c.Frame.Body || peer.Body==c.Upper || peer.Body==c.Lower) return false;
            if (!c.Right.Loaded) return (c.RightMask & ~Load.Collider)==0;
            return c.RightMask==Load.Full && peer.Active && c.Right.Geometry && c.Right.Inside && c.Right.Normal &&
                float.IsFinite(c.Right.Min) && c.Right.Gap>=0f && c.Right.Gap<Gate;
        }

        // Displacement per unit one-solve acceleration. The second solve inherits velocity
        // only. At readback the second interval uses its actual duration.
        internal static float Displacement(float drag,float firstDt,float nextDt)
        {
            float v=firstDt*MathF.Max(0f,1f-drag*firstDt);
            return v*(firstDt+nextDt*MathF.Max(0f,1f-drag*nextDt));
        }

        // The third interval carries the remaining velocity of the original pulse.
        internal static float Displacement(float drag,float first,float second,float third)
        {
            float sum=Displacement(drag,first,second);
            if (third==0f) return sum;
            float v=first*MathF.Max(0f,1f-drag*first)*MathF.Max(0f,1f-drag*second);
            return sum+v*third*MathF.Max(0f,1f-drag*third);
        }

        private static float PlannedDisplacement(float drag,float dt,int h)
        {
            if (h<=3) return Displacement(drag,dt,h>=2 ? dt : 0f,h==3 ? dt : 0f);
            float decay=MathF.Max(0f,1f-drag*dt), velocity=dt, distance=0f;
            for (int solve=0;solve<h;solve++)
            {
                velocity*=decay;
                distance+=dt*velocity;
            }
            return distance;
        }

        // Intersect the admitted decelerations with |baseline + coefficient * a| <= radius.
        private static bool Inside(Vector3 baseline,Vector3 coefficient,float radius,ref double low,ref double high)
        {
            double x=coefficient.x, y=coefficient.y, z=coefficient.z;
            double a=x*x+y*y+z*z, b=x*baseline.x+y*baseline.y+z*baseline.z;
            double c=(double)baseline.x*baseline.x+(double)baseline.y*baseline.y+(double)baseline.z*baseline.z-(double)radius*radius;
            if (a==0d) return c<=0d;
            double disc=b*b-a*c;
            if (!(disc>=0d)) return false;
            double d=Math.Sqrt(disc);
            low=Math.Max(low,(-b-d)/a); high=Math.Min(high,(-b+d)/a);
            return low<=high;
        }

        internal static Trial Choose(in Context c,Vector3 ankle,float rate) => Choose(c,ankle,rate,Target,2);
        internal static Trial ChooseBuffered(in Context c,Vector3 ankle,float rate) => Choose(c,ankle,rate,BufferedTarget,3);

        internal static bool RightUnloaded(in Context c) => PeerKnown(c) && !c.Right.Loaded &&
            !c.Right.Foot.Active && !c.Right.Foot.Precontact && c.RightMask==0;

        internal static Status ValidateCommand(in Context c,Vector3 ankle)
        {
            float dt=c.Frame.Step.Dt;
            if (!c.Frame.ClockValid || !(c.Frame.Age>=0f && c.Frame.Age<=FootContactGeometryLimits.RecoveryMaxSourceAgeSeconds))
                return Status.Clock;
            if (!c.LeftStrong) return Status.Stance;
            if (!c.HistoryGround) return Status.GroundEvidence;
            if (c.Concurrent) return Status.Concurrent;
            if (!PeerKnown(c)) return Status.Peer;
            if (!c.Hips.Bounded || c.Hips.Left!=c.Upper || c.Hips.Parent==c.Lower || c.Hips.Right==c.Lower)
                return Status.Hip;
            if (!c.Commands) return Status.Missing;
            float gap=ankle.magnitude;
            if (!(gap>0f && gap<Gate) || !V(ankle) ||
                c.Lower==0 || c.Upper==0 || c.Lower==c.Upper || c.Upper==c.Frame.Body || c.Lower==c.Frame.Body ||
                !Positive(c.Cap) || !Positive(c.KneeLimit) || !Positive(c.HipLimit) || !Positive(c.Mass) || !Positive(c.UpperMass) ||
                !Nonnegative(c.LowerDrag) || !Nonnegative(c.UpperDrag) ||
                !V(c.Raw) || !V(c.Issued) || !V(c.KneeImpulse) || !V(c.UpperImpulse) || !V(c.Normal) ||
                MathF.Abs(c.Normal.sqrMagnitude-1f)>.0001f || c.Normal.y<FootGroundIdentityReading.MinDot ||
                !V(c.KnownImpulse) || !V(c.LowerV) || !V(c.Knee) || !V(c.KneeV) || !V(c.Hip) || !V(c.HipV) ||
                c.Knee.magnitude>=c.KneeLimit || c.Hip.magnitude>=c.HipLimit || c.Issued.magnitude>c.Cap+.00001f ||
                !Same(Vector3.ClampMagnitude(c.Raw,c.Cap),c.Issued) || !Same(c.Issued*(c.Mass*dt),c.KneeImpulse) ||
                !Same(-Vector3.Dot(c.KneeImpulse,c.Normal)*c.Normal,c.UpperImpulse)) return Status.Command;
            return Status.Feasible;
        }

        // Minimum downward pulse that meets the 29 mm target at each forecast endpoint.
        internal static Trial ChooseTurnPrefix(in Context c,Vector3 ankle,float rate) =>
            Choose(c,ankle,rate,BufferedTarget,LeftTurnLoadPrefix.Lookahead);

        internal static Trial ChoosePoint(in Context c,Vector3 ankle,in LoadedAnklePoint.Path point)
        {
            int first=point.FirstGate;
            return first>0 ? Choose(c,ankle,0f,Target,first,point) : default;
        }

        private static Trial Choose(in Context c,Vector3 ankle,float rate,float target,int horizons,LoadedAnklePoint.Path? point=null)
        {
            var t=new Trial { State=ValidateCommand(c,ankle) };
            if (t.State!=Status.Feasible) return t;
            t.State=Status.Command;
            if (!point.HasValue && !Positive(rate)) return t;
            float dt=c.Frame.Step.Dt, gap=ankle.magnitude;
            float room=c.Cap*c.Cap-c.Issued.x*c.Issued.x-c.Issued.z*c.Issued.z;
            if (room<-.0001f) { t.State=Status.Budget; return t; }
            t.Available=c.Issued.y+MathF.Sqrt(MathF.Max(0f,room));
            // Do not reverse the known-command upward COM velocity in this model.
            t.VelocityLimit=(c.LowerV.y+c.KnownImpulse.y/c.Mass)/dt;
            if (!float.IsFinite(t.VelocityLimit)) return t;
            t.BudgetKnown=true;
            var axis=ankle/gap;
            var upperUnit=c.Normal*(c.Mass/c.UpperMass*c.Normal.y);
            double lo=0d,hi=double.PositiveInfinity;
            for (int h=1;h<=horizons;h++)
            {
                var native=point.HasValue ? point.Value.At(h) : axis*(gap+rate*dt*h);
                float l=PlannedDisplacement(c.LowerDrag,dt,h);
                if (!Inside(native,-Vector3.up*l,target,ref lo,ref hi))
                { t.State=Status.AnkleDirection; return t; }
            }
            t.AnkleNeed=(float)lo; t.AnkleNeedKnown=true;
            if (t.VelocityLimit<=0f) { t.State=Status.NoUpwardSpeed; return t; }
            hi=Math.Min(hi,Math.Min(t.Available,t.VelocityLimit));
            if (lo>hi)
            { t.State=lo>t.Available ? Status.Budget : Status.SpeedLimit; return t; }
            for (int h=1;h<=horizons;h++)
            {
                var lower=-Vector3.up*PlannedDisplacement(c.LowerDrag,dt,h);
                var upper=upperUnit*PlannedDisplacement(c.UpperDrag,dt,h);
                if (!Inside(c.Knee+c.KneeV*(dt*h),lower-upper,c.KneeLimit-.000001f,ref lo,ref hi))
                { t.State=Status.KneeLimit; return t; }
                if (!Inside(c.Hip+c.HipV*(dt*h),upper,c.HipLimit-.000001f,ref lo,ref hi))
                { t.State=Status.HipLimit; return t; }
            }
            t.DownA=(float)lo;
            t.Net=c.Issued-Vector3.up*t.DownA;
            t.UpperDeltaA=upperUnit*t.DownA;
            for (int h=1;h<=horizons;h++)
            {
                float time=dt*h;
                var lower=-Vector3.up*t.DownA*PlannedDisplacement(c.LowerDrag,dt,h);
                var upper=t.UpperDeltaA*PlannedDisplacement(c.UpperDrag,dt,h);
                var native=point.HasValue ? point.Value.At(h) : axis*(gap+rate*time);
                float a=(native+lower).magnitude;
                float k=(c.Knee+c.KneeV*time+lower-upper).magnitude;
                float hip=(c.Hip+c.HipV*time+upper).magnitude;
                if (!(a<Gate && k<c.KneeLimit && hip<c.HipLimit && t.DownA>0f && t.Net.magnitude<=c.Cap+.00001f))
                { t.State=Status.Command; return t; }
                if (h==1) { t.Ankle1=a; t.Knee1=k; t.Hip1=hip; }
                else if (h==2) { t.Ankle2=a; t.Knee2=k; t.Hip2=hip; }
                else if (h==3) { t.Ankle3=a; t.Knee3=k; t.Hip3=hip; }
            }
            t.State=Status.Feasible;
            return t;
        }

        // Upper end of the allowable single-pulse interval for a sensitivity check.
        // Keep the knee and hip bounds, even when the ankle forecast cannot reach Target.
        internal static Trial PointBudgetLimit(in Context c,Vector3 ankle,int horizons)
        {
            var t=new Trial { State=ValidateCommand(c,ankle) };
            if (t.State!=Status.Feasible) return t;
            float dt=c.Frame.Step.Dt;
            float room=c.Cap*c.Cap-c.Issued.x*c.Issued.x-c.Issued.z*c.Issued.z;
            t.VelocityLimit=(c.LowerV.y+c.KnownImpulse.y/c.Mass)/dt;
            if (room<-.0001f || !float.IsFinite(t.VelocityLimit) || horizons<1 || horizons>3)
            { t.State=Status.Command; return t; }
            t.Available=c.Issued.y+MathF.Sqrt(MathF.Max(0f,room)); t.BudgetKnown=true;
            if (t.VelocityLimit<=0f) { t.State=Status.NoUpwardSpeed; return t; }
            double lo=0d, hi=Math.Min(t.Available,t.VelocityLimit);
            var unit=c.Normal*(c.Mass/c.UpperMass*c.Normal.y);
            for (int h=1;h<=horizons;h++)
            {
                var lower=-Vector3.up*PlannedDisplacement(c.LowerDrag,dt,h);
                var upper=unit*PlannedDisplacement(c.UpperDrag,dt,h);
                if (!Inside(c.Knee+c.KneeV*(h*dt),lower-upper,c.KneeLimit-.000001f,ref lo,ref hi))
                { t.State=Status.KneeLimit; return t; }
                if (!Inside(c.Hip+c.HipV*(h*dt),upper,c.HipLimit-.000001f,ref lo,ref hi))
                { t.State=Status.HipLimit; return t; }
            }
            t.DownA=(float)hi;
            t.Net=c.Issued-t.DownA*Vector3.up;
            t.UpperDeltaA=unit*t.DownA;
            t.State=t.DownA>0f && ValidPair(c,t) ? Status.Feasible : Status.Budget;
            return t;
        }

        // A follow-up cancels only the current positive support-normal part of the knee pair.
        // A new native command and one settled interval are required for each of the two solves.
        internal static Trial ChooseUpwardLimit(in Context c,Vector3 before,Vector3 after)
        {
            var t=new Trial { LimitNormal=true, State=ValidateCommand(c,after) };
            if (t.State!=Status.Feasible) return t;
            if (!RightUnloaded(c)) { t.State=Status.Peer; return t; }
            if (!V(before) || after.sqrMagnitude<=before.sqrMagnitude || Vector3.Dot(after,c.Normal)<=0f)
            { t.State=Status.AnkleNotSeparating; return t; }
            float upward=Vector3.Dot(c.Issued,c.Normal);
            if (!Positive(upward)) { t.State=Status.NoUpwardCommand; return t; }
            float dt=c.Frame.Step.Dt;
            var knownV=c.LowerV+c.KnownImpulse/c.Mass;
            // Preserve both the 203 world-Y speed bound and the non-reversal bound along a tilted normal.
            t.VelocityLimit=MathF.Min(knownV.y/c.Normal.y,Vector3.Dot(knownV,c.Normal))/dt;
            t.BudgetKnown=float.IsFinite(t.VelocityLimit);
            if (!t.BudgetKnown || upward>t.VelocityLimit) { t.State=Status.SpeedLimit; return t; }
            return NormalPair(c,t,upward);
        }

        private static Trial NormalPair(in Context c, Trial t, float down)
        {
            float dt=c.Frame.Step.Dt;
            var delta=-down*c.Normal;
            t.DownA=down; t.Net=c.Issued+delta;
            t.UpperDeltaA=-Vector3.Dot(delta,c.Normal)*(c.Mass/c.UpperMass)*c.Normal;
            if (!(t.Net.magnitude<=c.Cap) || !V(t.UpperDeltaA)) { t.State=Status.Budget; return t; }
            var dl=delta*PlannedDisplacement(c.LowerDrag,dt,1);
            var du=t.UpperDeltaA*PlannedDisplacement(c.UpperDrag,dt,1);
            t.Knee1=(c.Knee+c.KneeV*dt+dl-du).magnitude;
            t.Hip1=(c.Hip+c.HipV*dt+du).magnitude;
            if (!(t.Knee1<c.KneeLimit-.000001f)) t.State=Status.KneeLimit;
            else if (!(t.Hip1<c.HipLimit-.000001f)) t.State=Status.HipLimit;
            return t;
        }

        // Evaluate the extra amendment relative to the ordinary two-solve normal limit.
        // The last solved separation rate already contains the angular contribution at the ankle.
        // Only the extra COM pulse is propagated. Future free-knee and ground responses are unknown.
        internal static Trial ChooseReserve(in Context c, Vector3 before, Vector3 after, float previousDt,
            Trial baseline, bool first, out float rate, out float forecast)
            => ForecastReserve(c,before,after,previousDt,baseline,first ? 4 : 2,first,out rate,out forecast);

        // The physical policy above retains its original horizons. The read-only carry comparison
        // also uses the same sphere intersection and non-reversal checks on a two-solve horizon.
        internal static Trial ForecastReserve(in Context c, Vector3 before, Vector3 after, float previousDt,
            Trial baseline, int horizon, bool addExtra, out float rate, out float forecast)
        {
            rate=forecast=float.NaN;
            if (baseline.State!=Status.Feasible) return baseline;
            float gap=after.magnitude, dt=c.Frame.Step.Dt;
            if (!Positive(previousDt) || !Positive(dt))
            { baseline.State=Status.Clock; return baseline; }
            rate=(gap-before.magnitude)/previousDt;
            forecast=gap+rate*(dt*horizon);
            if (!Positive(rate) || !float.IsFinite(forecast))
            { baseline.State=Status.Command; return baseline; }
            if (forecast<=BufferedTarget)
            { baseline.State=Status.WithinReserve; return baseline; }
            if (!addExtra) return baseline;

            var axis=after/gap;
            float speed=dt, displacement=0f;
            double low=0d, high=double.PositiveInfinity;
            for (int h=1;h<=horizon;h++)
            {
                speed*=MathF.Max(0f,1f-c.LowerDrag*dt);
                displacement+=speed*dt;
                if (!Inside(axis*(gap+rate*(dt*h)),-c.Normal*displacement,BufferedTarget,ref low,ref high))
                { baseline.State=Status.AnkleDirection; return baseline; }
            }
            baseline.ExtraNormalA=(float)low;
            float down=baseline.DownA+baseline.ExtraNormalA;
            if (!Positive(baseline.ExtraNormalA) || !(down>baseline.DownA) || down>baseline.VelocityLimit)
            { baseline.State=Status.SpeedLimit; return baseline; }
            return NormalPair(c,baseline,down);
        }

        private static bool V(Vector3 v) => HipPointPairMobility.V(v);
        private static bool Positive(float x) => float.IsFinite(x) && x>0f;
        private static bool Nonnegative(float x) => float.IsFinite(x) && x>=0f;
        private static bool Same(Vector3 a,Vector3 b) => V(a) && V(b) && (a-b).magnitude<=.0001f;
    }
}
