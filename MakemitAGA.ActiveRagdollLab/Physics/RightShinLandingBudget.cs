using System;
using UnityEngine;
using RuntimeClock = MakemitAGA.ActiveRagdollLab.Runtime.SourceStepContext;
using Translation = MakemitAGA.ActiveRagdollLab.Physics.LeftLegHeightPreparation.Translation;
using Row = MakemitAGA.ActiveRagdollLab.Physics.RightLandingSpeedReplay.Row;
using Phase = MakemitAGA.ActiveRagdollLab.Physics.FootLandingOpportunityAudit.Phase;

namespace MakemitAGA.ActiveRagdollLab.Physics
{
    // A free, child-only knee COM tether and a separate free ankle COM tether.
    // Both offsets are world translations. Conditioning on the recorded upper/pelvis and
    // angular commands keeps the hip, native material levers and orientations unchanged.
    internal static class RightShinLandingBudget
    {
        internal const float Share=.5f;
        internal enum Gate { Eligible, Owner, Phase, PriorDepth, Source, Surface, Height, AnkleGap,
            ConcurrentPreparation, InsufficientDescent, MissingShoe, MissingPose, MissingJoints, JointGap, MissingEntry }
        internal static bool Unknown(Gate gate) => gate is Gate.MissingShoe or Gate.MissingPose or Gate.MissingJoints or Gate.MissingEntry;
        internal static Gate Seed(in Row r)
        {
            var p=r.P;
            if (p.Formal || p.Precontact) return Gate.Owner;
            if (!p.Strong || p.Phase!=Phase.Approach) return Gate.Phase;
            if (p.Latch!=0 || r.Pending) return Gate.PriorDepth;
            if (!p.Fresh || !RuntimeClock.MeasuredMotionInterval(p.Source.Dt) || !SolveInterval(p.Step.Dt)) return Gate.Source;
            if (!p.Five || !p.Qualified) return Gate.Surface;
            if (!float.IsFinite(p.Box.Box)) return Gate.MissingPose;
            if (OrdinaryFootEntry.TooDeep(p.Box.Box) || p.Box.Box>FootContactGeometryLimits.RecoveryMaxGapMeters) return Gate.Height;
            if (!r.Free || !r.Pose || !p.PoseKnown) return Gate.MissingPose;
            if (!r.Issued || !float.IsFinite(r.Native.Box)) return Gate.MissingShoe;
            if (!OrdinaryFootEntry.TooDeep(r.Native.Box)) return Gate.Height;
            if (r.Prepared) return Gate.ConcurrentPreparation;
            if (!p.NativeProbes()) return Gate.MissingPose;
            if (!p.HasEntry) return Gate.MissingEntry;
            if ((p.Box.FootAnkle-p.Box.LowerAnkle).magnitude>StanceLoadAdmission.MaxAnchorMeters) return Gate.AnkleGap;
            if (!p.Input.Joints || p.Input.Upper==0 || p.Input.Parent==0 || !float.IsFinite(p.Input.ShinVy)) return Gate.MissingJoints;
            if (!HealthyJoints(p)) return Gate.JointGap;
            // A constant-velocity screen at the actual first ramp weight. The full decision
            // requires the native predicted shin point and two separate three-axis budgets.
            float firstRise=Weight(p.Step.Dt,p.Step.Dt)*MathF.Max(0f,-p.Input.ShinVy)*p.Step.Dt;
            return r.Native.Box+firstRise>=RightReleaseDescent.Low ? Gate.Eligible : Gate.InsufficientDescent;
        }
        internal static bool HealthyJoints(in RightLandingCoordination.Point p) =>
            p.Input.Joints && p.Input.HipGap>=0f && p.Input.HipGap<HipCharacterJointResponseIsolation.TetherAnchorValidityMeters &&
            p.Input.KneeDelta.magnitude<KneeCharacterJointResponseIsolation.TetherAnchorValidityMeters;
        internal static bool SolveInterval(float dt) => dt>0f && dt<=StanceLoadAdmission.MaxAgeSeconds;
        internal static float Weight(float elapsed,float seedDt)
        {
            float u=Math.Clamp(elapsed/(2f*seedDt),0f,1f);
            return Share*u*u*(3f-2f*u);
        }

        internal struct Receipt
        {
            internal string Issue;
            internal bool Measured;
            internal Vector3 UpperHip, UpperKnee, LowerKnee;
            internal LeftShinForecast.Result Shin;
        }
        internal struct State
        {
            internal Translation Lower, Shoe;
            internal Vector3 PreviousLowerVelocity;
            internal float Elapsed;
        }
        internal struct Demand
        {
            internal Vector3 KneeFeedback, ShoeFeedback, KneeNet, ShoeNet;
            internal float Target, KneeCap, ShoeCap, ForecastGap, ForecastKnee;
            internal bool Computed;
        }

        // Invert the same semi-implicit, damped update used by LeftShinForecast and
        // RightFootLandingForecast. The native applied XYZ already includes the selected clamp.
        internal static Vector3 Net(in Translation body,float target,Vector3 native,float dt,float damping) =>
            native+(((Vector3.up*target-body.Position)/(dt*damping))-body.Velocity)/dt;

        internal static string Advance(in Row seed,in Row r,in Receipt receipt,bool half,ref State state,out Demand demand)
        {
            demand=default;
            if (receipt.Issue!=null) return receipt.Issue;
            var shin=receipt.Shin;
            if (!receipt.Measured || shin.State!=LeftShinForecast.Status.Predicted) return "MissingShinReceipt";
            var k=shin.Knee; var a=r.Law; float dt=r.P.Step.Dt;
            if (!SolveInterval(dt) || !(k.Cap>0f && float.IsFinite(k.Cap) && k.Kp>0f && float.IsFinite(k.Kp) &&
                k.Kd>=0f && float.IsFinite(k.Kd) && float.IsFinite(k.HardGap) && k.HardGap>StanceLoadAdmission.MaxAnchorMeters && k.Drag>=0f && float.IsFinite(k.Drag)) ||
                !HipPointPairMobility.V(k.Raw) || !HipPointPairMobility.V(k.Applied) ||
                !((Vector3.ClampMagnitude(k.Raw,k.Cap)-k.Applied).sqrMagnitude<=1e-8f)) return "KneeCommandMismatch";
            if (!a.Valid || a.Tether.IssuedLocal!=r.P.Local ||
                !(MathF.Abs(a.Tether.BaselineAppliedY-a.Applied.y)<=.0001f)) return "ShoeCommandMismatch";
            float dk=MathF.Max(0f,1f-dt*k.Drag), da=MathF.Max(0f,1f-dt*a.Drag);
            if (!(dk>0f && da>0f)) return "NoDampedResponse";
            var lower=state.Lower; var shoe=state.Shoe;
            // The parent transport owner divides successive lower point velocity differences
            // by THIS solve's dt. Pure COM translation leaves its angular term unchanged.
            var parentDelta=(lower.Velocity-state.PreviousLowerVelocity)/dt;
            var kneeRaw=k.Raw-lower.Position*k.Kp-lower.Velocity*k.Kd;
            var shoeRaw=LeftLegHeightPreparation.FootRaw(a.Tether,lower,shoe,parentDelta);
            float target=half ? Weight(state.Elapsed+dt,seed.P.Step.Dt)*(seed.P.Box.LowerAnkle.y-shin.LowerAnkle.y) : 0f;
            var d=new Demand { Target=target,KneeCap=k.Cap,ShoeCap=a.Cap,
                KneeFeedback=Vector3.ClampMagnitude(kneeRaw,k.Cap),ShoeFeedback=Vector3.ClampMagnitude(shoeRaw,a.Tether.SelectedCap),
                KneeNet=Net(lower,target,k.Applied,dt,dk), ShoeNet=Net(shoe,target,a.Applied,dt,da) };
            if (!HipPointPairMobility.V(d.KneeNet) || !HipPointPairMobility.V(d.ShoeNet) ||
                !HipPointPairMobility.V(d.KneeFeedback) || !HipPointPairMobility.V(d.ShoeFeedback)) return "InvalidDemand";
            var newLower=lower.Advance(d.KneeNet-k.Applied,dt,dk);
            var newShoe=shoe.Advance(d.ShoeNet-a.Applied,dt,da);
            d.ForecastGap=(r.Native.Foot+newShoe.Position-shin.LowerAnkle-newLower.Position).magnitude;
            d.ForecastKnee=(shin.LowerKnee-shin.UpperKnee+newLower.Position).magnitude;
            d.Computed=true; demand=d;
            if (half)
            {
                // The foot cap selector depends on the changed velocity. Admit only commands
                // and ordinary feedback within the guaranteed base AND selected cap.
                if (shoeRaw.magnitude>a.Cap+.00001f || a.Tether.Raw.magnitude>a.Cap+.00001f) return "ShoeSelectorBudget";
                if (d.KneeNet.magnitude>k.Cap+.00001f) return "KneeBudget";
                if (d.ShoeNet.magnitude>a.Cap+.00001f) return "ShoeBudget";
            }
            if (!(d.ForecastKnee<k.HardGap)) return "ForecastKneeGap";
            if (!(d.ForecastGap<a.Tether.HardGap) ||
                (half && d.ForecastGap>StanceLoadAdmission.MaxAnchorMeters)) return "ForecastAnkleGap";
            state=new State { Lower=newLower, Shoe=newShoe, PreviousLowerVelocity=lower.Velocity, Elapsed=state.Elapsed+dt };
            return null;
        }

        internal static float EndpointError(in Row prior,in Receipt from,in Row now,in Receipt to)
        {
            if (!from.Measured || from.Shin.State!=LeftShinForecast.Status.Predicted || !to.Measured || !prior.Issued || !now.Pose)
                return float.NaN;
            var p=now.P; var s=from.Shin; float dt=prior.P.Step.Dt;
            var nativeV=(prior.V+prior.Law.Applied*dt)*MathF.Max(0f,1f-prior.Law.Drag*dt);
            float foot=MathF.Max(RightReleaseShoeRotation.NativeCornerError(prior.Native,p.Box,now.Com),
                MathF.Max(MathF.Abs(prior.Native.Box-p.Box.Box),(nativeV-now.V).magnitude*dt));
            float lower=MathF.Max((s.LowerAnkle-p.Box.LowerAnkle).magnitude,(s.LowerKnee-to.LowerKnee).magnitude);
            float upper=MathF.Max((s.UpperKnee-to.UpperKnee).magnitude,(s.Hip-to.UpperHip).magnitude);
            return MathF.Max(foot,MathF.Max(lower,upper));
        }
    }
}
