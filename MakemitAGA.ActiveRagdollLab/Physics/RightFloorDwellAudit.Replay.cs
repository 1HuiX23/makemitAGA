using System;
using System.Text;
using UnityEngine;
using Phase = MakemitAGA.ActiveRagdollLab.Physics.FootLandingOpportunityAudit.Phase;
using Seq = MakemitAGA.ActiveRagdollLab.Physics.RightReleaseIssuedSequence;
using Rot = MakemitAGA.ActiveRagdollLab.Physics.RightReleaseShoeRotation;
using Post = MakemitAGA.ActiveRagdollLab.Physics.RightPostPrecontactReplay;
using Reject = MakemitAGA.ActiveRagdollLab.Physics.FootGroundIdentityReading.Reject;

namespace MakemitAGA.ActiveRagdollLab.Physics
{
    internal sealed partial class RightFloorDwellAudit
    {
        private sealed class EntryPath
        {
            private readonly bool _credit;
            private RightLandingDwell _hold;
            private OrdinaryFootEntry.Trail _entry;
            private bool _sawStrong;
            internal int First, Load1, Load2, Last;
            internal string End;

            internal EntryPath(bool credit, in RightLandingDwell prior)
            {
                _credit=credit;
                _hold=credit ? prior : default;
            }

            internal void Read(in Sample s, bool strong, bool identity, bool ready, bool inside, float bottom,
                string loadGate, bool checkNative)
            {
                if (End!=null) return;
                int local=s.Frame.Local;
                Last=local;
                _hold.Read(local,s.Frame.Pose.Box.Dt,identity && (_credit || strong));
                bool confirmed=s.Phase==Phase.Stance;
                if (First!=0)
                {
                    if (!confirmed || !strong) { End="StrongStanceExit"; return; }
                    if (!identity || loadGate!="Ready") { End=identity ? loadGate : "LoadIdentityLost"; return; }
                    if (local==First+1) Load1=local;
                    else if (local==First+2 && Load1!=0) { Load2=local; End="TwoFreeLoadGeometrySteps"; }
                    return;
                }
                if (!strong || !identity)
                {
                    _entry=default;
                    if (_sawStrong) End=strong ? "IdentityLost" : "StrongStanceExit";
                    return;
                }
                _sawStrong=true;
                if (checkNative && (!s.HasEntry || s.NativeHeld!=_hold.Held ||
                    s.NativeConfirmed!=confirmed || s.NativeReady!=ready))
                { End="NativeEntryMismatch"; return; }

                var sample=new OrdinaryFootEntry.Sample { Local=local, Floor=s.Frame.Floor, Confirmed=confirmed,
                    IdentityHeld=_hold.Held, LegacyReady=ready, NativeInside=inside, NativeSole=bottom };
                var decision=_entry.Observe(sample,inside,bottom);
                if (checkNative && (decision==OrdinaryFootEntry.Decision.Miss)!=s.Miss) End="NativeEntryMismatch";
                else if (decision==OrdinaryFootEntry.Decision.Miss) End="DepthLatch";
                else if (decision==OrdinaryFootEntry.Decision.Ordinary) First=local;
            }

            internal void Append(StringBuilder b,int seed,string name,string cutoff)
            {
                b.Append("\nRIGHT_FLOOR_DWELL_LANE_V042420/seed-lane=").Append(seed).Append('|').Append(name)
                    .Append("/entry-ready1-ready2-last=").Append(First).Append('|').Append(Load1).Append('|').Append(Load2)
                    .Append('|').Append(Last).Append("/end=").Append(End??cutoff??"Open");
            }
        }

        // Only center and spread can be re-evaluated from a changed pose on this measured
        // static plane. A different collider, unknown normal or unclosed native step stops the comparison.
        private static bool Surface(in Sample s)
        {
            var f=s.Frame;
            if (!s.NativeInside || !s.Ground.Observed || s.Ground.Collider!=f.Floor || s.Gait.Hits!=5 ||
                !s.Gait.Same || s.Gait.Surface!=f.Floor || (s.Ground.Reasons & ~(Reject.Center|Reject.Spread))!=0 ||
                s.NativeQualified!=s.Ground.Qualified) return false;
            var box=f.Pose.Box;
            var measured=Seq.Five(box,box.FootAnkle,box.FootR,f.Up);
            return measured.OnPlane && MathF.Abs(measured.Center-s.Ground.Center)<=LandingFootTraction.LandingMargin &&
                MathF.Abs(measured.Spread-s.Ground.Spread)<=LandingFootTraction.LandingMargin;
        }

        private static void Replay(StringBuilder b,Window w,bool prepare)
        {
            var strict=new EntryPath(false,default);
            var credit=new EntryPath(true,w.Prior);
            var move=new Post.Translation();
            var pose=default(Rot.State);
            var solve=default(Rot.Solve);
            string cutoff=w.DetailEnd;
            for (int i=0;i<w.Count;i++)
            {
                ref readonly var row=ref w.Rows[i];
                var f=row.Frame;
                var box=f.Pose.Box;
                if (!Surface(row)) { cutoff="UnverifiedSurface"; break; }
                if (i>0)
                {
                    var prev=w.Rows[i-1].Frame;
                    var expectedV=(prev.Pose.Velocity+prev.Motion.AppliedLinearA*prev.Pose.Box.Dt)*
                        MathF.Max(0f,1f-prev.Motion.LinearDrag*prev.Pose.Box.Dt);
                    if (!(Rot.NativeCornerError(prev.Issued,box,f.Pose.Com)<=LandingFootTraction.LandingMargin) ||
                        !(MathF.Abs(prev.Issued.Box-box.Box)<=LandingFootTraction.LandingMargin) ||
                        !((expectedV-f.Pose.Velocity).magnitude*prev.Pose.Box.Dt<=LandingFootTraction.LandingMargin))
                    { cutoff="NativeEndpointMismatch"; break; }
                }
                if (!prepare || i==0) pose=Rot.State.Native(f);
                else
                {
                    string problem=Rot.CloseSolve(solve,f,out pose);
                    if (problem!=null) { cutoff=problem; break; }
                }

                var foot=prepare ? move.Position+Rot.Ankle(f.Pose.Com,box.FootAnkle,box.FootR,pose.FootR) : box.FootAnkle;
                var lower=prepare ? Rot.Ankle(f.LowerCom,box.LowerAnkle,f.LowerR,pose.LowerR) : box.LowerAnkle;
                float gap=(foot-lower).magnitude;
                if (!(gap<FootContactGeometryLimits.AnchorValidityMeters) ||
                    !((box.FootAnkle-box.LowerAnkle).magnitude<FootContactGeometryLimits.AnchorValidityMeters))
                { cutoff="HardAnkleGap"; break; }

                var probes=Seq.Five(box,foot,pose.FootR,f.Up);
                bool inside=FootBoxGeometry.Inside(foot,pose.FootR,box.Center,box.Half,box.FloorCenter,box.FloorHalf);
                bool identity=prepare ? inside && probes.WithinIdentity : row.NativeQualified;
                float bottom=prepare ? RightFootTorqueForecast.Clearance(box,foot,pose.FootR) : box.Box;
                float ray=prepare ? MathF.Abs(probes.Center)+probes.Spread*.5f : row.Gait.Clearance;
                bool strong=prepare ? probes.OnPlane && row.Gait.WithClearance(ray).Stance : row.Gait.Stance;
                bool ready=identity && ray<=FootGroundIdentityReading.MaxCenter;
                float pred=RightShoeLoadFollow.AdmissionPrediction(box,foot,pose.FootR,f.Pose.Com+move.Position,
                    f.Pose.Velocity+move.Velocity,pose.FootW);
                if (!float.IsFinite(bottom) || !float.IsFinite(pred)) { cutoff="MissingCornerMotion"; break; }
                string load=RightShoeLoadFollow.GeometryGate(box,foot,pose.FootR,f.Up,bottom,pred,gap,out _);
                strict.Read(row,strong,identity,ready,inside,bottom,load,!prepare);
                credit.Read(row,strong,identity,ready,inside,bottom,load,false);
                b.Append("\nRIGHT_FLOOR_DWELL_STEP_V042420/seed-prepared-local=").Append(w.Seed.Local).Append('|')
                    .Append(prepare).Append('|').Append(f.Local).Append("/min-pred-gap-spread-maxRayMm=")
                    .Append(N(1000d*bottom)).Append('|').Append(N(1000d*pred)).Append('|').Append(N(1000d*gap))
                    .Append('|').Append(N(1000d*probes.Spread)).Append('|').Append(N(1000d*ray))
                    .Append("/strong-identity-entryGeometry-loadGate=").Append(strong).Append('|').Append(identity).Append('|')
                    .Append(ready).Append('|').Append(load);
                if ((strict.End!=null && credit.End!=null) || i==w.Count-1) break;
                if (!prepare) continue;
                bool pulse=i<Post.ApproachPulseSteps;
                Vector3 tetherCorrection=default;
                string issue=Rot.VerifyNative(f) ?? move.Advance(f,pose,out tetherCorrection);
                if (issue==null) issue=Rot.IssueVerified(f,pose,pulse,w.LevelEighths,move.Position,out solve);
                if (issue!=null) { cutoff=issue; break; }
                b.Append("\nRIGHT_FLOOR_DWELL_COMMAND_V042420/seed-local=").Append(w.Seed.Local).Append('|').Append(f.Local)
                    .Append("/pulse-relativeA-torqueNm-extraTorqueNm-tetherDeltaA=").Append(pulse).Append('|')
                    .Append(N(solve.RelativeA)).Append('|').Append(N(solve.Torque.magnitude)).Append('|')
                    .Append(N(solve.ExtraTorque.magnitude)).Append('|').Append(N(tetherCorrection.magnitude));
            }
            strict.Append(b,w.Seed.Local,prepare ? "PoseOnly" : "Native",cutoff);
            credit.Append(b,w.Seed.Local,prepare ? "PoseAndDwell" : "DwellOnly",cutoff);
        }
    }
}
