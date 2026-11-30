using System;
using System.Text;
using UnityEngine;
using MakemitAGA.ActiveRagdollLab.Runtime;
using F = MakemitAGA.ActiveRagdollLab.Physics.RightFootLandingForecast;
using A = MakemitAGA.ActiveRagdollLab.Physics.RightFootTorqueForecast;
using Tick = MakemitAGA.ActiveRagdollLab.Physics.BilateralFootTransitionTrace.Tick;

namespace MakemitAGA.ActiveRagdollLab.Physics
{
    internal sealed partial class RightReleaseIssuedSequence
    {
        // Two reusable receipts on the right foot keep large motion packets out of every bilateral Tick.
        // The window copies its numeric predictions before either receipt can be reused.
        internal sealed class Receipt
        {
            internal PhysicsStepContext Step;
            internal SourceStepContext Source;
            internal int Local, Root, Foot, Lower, Floor;
            internal F.Pose Pose;
            internal F.Motion Motion;
            internal F.Result Issued;
            internal F.Pair Pair;
            internal Quaternion LowerR, RelativeTarget;
            internal Vector3 LowerCom, LowerW, Up, TargetW, TargetFF;
            internal float LowerDrag, LowerMaxW;
            internal bool Geometry, Predicted, PairReady, ApproachPrepared;
            internal string Missing, PairIssue;
            // Each nested motion/pose packet is a value type. The owner reuses this outer slot on the second following PRE.
            internal Receipt Snapshot() => (Receipt)MemberwiseClone();

            internal void Start(in Tick t)
            {
                Step=t.Step; Source=t.Source.Clock; Local=t.Local; Root=t.Source.Root; Floor=t.Floor;
                Foot=t.Body; Lower=t.DescentShoe.LowerBody;
                Geometry=Predicted=PairReady=ApproachPrepared=false; Missing=PairIssue=null;
                Pose=default; Motion=default; Issued=default; Pair=default;
            }
            internal bool Matches(in Tick t) => t.Local==Local && t.Body==Foot && t.Floor==Floor && t.Source.Root==Root &&
                t.DescentShoe.Known && t.DescentShoe.LowerBody==Lower && Step.Matches(t.Step) && Source.Matches(t.Source.Clock);
        }

        // Keep the numeric receipt, never the reusable owner slot. Retain it for the
        // first crossing, pulse steps and a bounded set of mispredictions at STOP.
        internal readonly struct NativeInput
        {
            internal readonly int Local;
            private readonly F.Pose _p;
            private readonly F.Motion _m;
            private readonly F.Pair _pair;
            private readonly bool _pairReady, _approachPrepared;
            private readonly Quaternion _lowerR,_target;
            private readonly Vector3 _lowerCom,_lowerW,_up,_targetW,_ff;
            private readonly float _lowerDrag,_lowerMax;
            internal NativeInput(Receipt f)
            {
                Local=f.Local; _p=f.Pose; _m=f.Motion; _pair=f.Pair; _pairReady=f.PairReady; _approachPrepared=f.ApproachPrepared;
                _lowerR=f.LowerR; _target=f.RelativeTarget; _lowerCom=f.LowerCom; _lowerW=f.LowerW; _up=f.Up;
                _targetW=f.TargetW; _ff=f.TargetFF; _lowerDrag=f.LowerDrag; _lowerMax=f.LowerMaxW;
            }
            private static StringBuilder V(StringBuilder b,Vector3 v) => b.Append(N(v.x)).Append(',').Append(N(v.y)).Append(',').Append(N(v.z));
            private static StringBuilder Q(StringBuilder b,Quaternion q) => b.Append(N(q.x)).Append(',').Append(N(q.y)).Append(',').Append(N(q.z)).Append(',').Append(N(q.w));
            internal void Append(StringBuilder b,int origin,bool post=false,int approachSeed=0,RightPostPrecontactReplay.Timing timing=RightPostPrecontactReplay.Timing.StrongApproach,bool follow=false)
            {
                var a=_m.Angular; var box=_p.Box;
                if (follow) b.Append("\nRIGHT_SHOE_LOAD_FOLLOW_INPUT_V042280/origin-local=").Append(origin);
                else if (approachSeed!=0) b.Append(RightPostPrecontactReplay.ApproachTag(timing,"INPUT")).Append("origin-seed-local=").Append(origin).Append('|').Append(approachSeed);
                else b.Append(post ? "\nRIGHT_POST_PRECONTACT_INPUT_V042240/origin-local=" : "\nRIGHT_RELEASE_ISSUED_INPUT_V042220/origin-local=").Append(origin);
                b.Append('|').Append(Local)
                    .Append("/dt=").Append(N(box.Dt)).Append("/com-v-w-netLinearA=");
                V(b,_p.Com).Append('|'); V(b,_p.Velocity).Append('|'); V(b,_p.W).Append('|'); V(b,_m.AppliedLinearA);
                b.Append("/shoeMass-drag-angularDrag-maxW=").Append(N(a.Mass)).Append('|').Append(N(_m.LinearDrag)).Append('|').Append(N(a.Drag)).Append('|').Append(N(a.MaxW));
                b.Append("/shoeR-principal-inertia="); Q(b,box.FootR).Append('|'); Q(b,a.WorldPrincipal).Append('|'); V(b,a.Inertia);
                b.Append("/transport-drive-supportNm="); V(b,a.Transport).Append('|'); V(b,a.Drive).Append('|'); V(b,a.Support);
                b.Append("/foot-lowerAnkle-center-halfM="); V(b,box.FootAnkle).Append('|'); V(b,box.LowerAnkle).Append('|'); V(b,box.Center).Append('|'); V(b,box.Half);
                b.Append("/floorCenter-half-up="); V(b,box.FloorCenter).Append('|'); V(b,box.FloorHalf).Append('|'); V(b,_up);
                if (post || approachSeed!=0 || follow)
                {
                    var tether=_m.Tether;
                    b.Append("/tetherLocal=").Append(tether.IssuedLocal);
                    if (tether.IssuedLocal==Local)
                    {
                        b.Append("/rawA="); V(b,tether.Raw);
                        b.Append("/Kp-Kd-base-selected-baselineY=").Append(N(tether.Kp)).Append('|').Append(N(tether.Kd))
                            .Append('|').Append(N(tether.BaseCap)).Append('|').Append(N(tether.SelectedCap)).Append('|').Append(N(tether.BaselineAppliedY));
                    }
                }
                b.Append("/pairReady=").Append(_pairReady);
                if (_approachPrepared) b.Append("/physicalApproach237=True");
                if (!_pairReady) return;
                b.Append("/shinCom-w-r-principal-inertia="); V(b,_lowerCom).Append('|'); V(b,_lowerW).Append('|'); Q(b,_lowerR).Append('|'); Q(b,_pair.LowerPrincipal).Append('|'); V(b,_pair.LowerInertia);
                b.Append("/shinMass-angularDrag-maxW=").Append(N(_pair.LowerMass)).Append('|').Append(N(_lowerDrag)).Append('|').Append(N(_lowerMax));
                b.Append("/relativeTarget-targetW-ff-realizedA="); Q(b,_target).Append('|'); V(b,_targetW).Append('|'); V(b,_ff).Append('|'); V(b,_pair.RealizedRelativeA);
            }
        }

        internal readonly struct Probes
        {
            internal readonly float Center, Spread;
            internal readonly bool OnPlane;
            internal Probes(float center,float spread,bool onPlane) { Center=center; Spread=spread; OnPlane=onPlane; }
            internal bool WithinIdentity => OnPlane && MathF.Abs(Center)<=FootGroundIdentityReading.MaxCenter && Spread<=FootGroundIdentityReading.MaxSpread;
        }

        // On the selected horizontal box the ray clearance is vertical height / rootUp.y.
        // Project the actual center/toe/heel/left/right ray intersections, including their finite reach.
        internal static Probes Five(in RightKneePivot.Frame box,Vector3 ankle,Quaternion rotation,Vector3 up)
        {
            if (!HipPointPairMobility.V(up) || MathF.Abs(up.sqrMagnitude-1f)>.001f || !(up.y>0f) ||
                !A.ValidRotation(rotation)) return new Probes(float.NaN,float.NaN,false);
            var sole=ankle+rotation*(box.Center-Vector3.up*box.Half.y);
            var x=rotation*Vector3.right*(2f*FootBoxGeometry.ProbeSizeFraction*box.Half.x);
            var z=rotation*Vector3.forward*(2f*FootBoxGeometry.ProbeSizeFraction*box.Half.z);
            float top=box.FloorCenter.y+box.FloorHalf.y;
            float center=(sole.y-top)/up.y;
            float radius=MathF.Max(MathF.Abs(x.y),MathF.Abs(z.y))/up.y;
            var hit=sole-up*center-box.FloorCenter;
            var hx=x-up*(x.y/up.y);var hz=z-up*(z.y/up.y);
            bool on=center-radius>=-FootBoxGeometry.ProbeLiftMeters && center+radius<=FootBoxGeometry.ProbeBelowMeters &&
                MathF.Abs(hit.x)+MathF.Max(MathF.Abs(hx.x),MathF.Abs(hz.x))<=box.FloorHalf.x &&
                MathF.Abs(hit.z)+MathF.Max(MathF.Abs(hx.z),MathF.Abs(hz.z))<=box.FloorHalf.z;
            return new Probes(center,2f*radius,on);
        }
        internal static bool SameProbes(in Tick t,in Probes measured) => t.Full && t.RightIdentity.Observed &&
            t.RightIdentity.Collider==t.Floor && measured.OnPlane &&
            MathF.Abs(measured.Spread-t.RightIdentity.Spread)<=LandingFootTraction.LandingMargin &&
            MathF.Abs(measured.Center-t.RightIdentity.Center)<=LandingFootTraction.LandingMargin;
    }
}
