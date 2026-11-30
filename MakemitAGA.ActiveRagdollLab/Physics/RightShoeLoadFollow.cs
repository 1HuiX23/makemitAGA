using System;
using System.Collections.Generic;
using System.Text;
using UnityEngine;
using MakemitAGA.ActiveRagdollLab.Runtime;
using Tick = MakemitAGA.ActiveRagdollLab.Physics.BilateralFootTransitionTrace.Tick;
using Frame = MakemitAGA.ActiveRagdollLab.Physics.RightReleaseIssuedSequence.Receipt;
using Replay = MakemitAGA.ActiveRagdollLab.Physics.RightPostPrecontactReplay;
using Rot = MakemitAGA.ActiveRagdollLab.Physics.RightReleaseShoeRotation;
using Seq = MakemitAGA.ActiveRagdollLab.Physics.RightReleaseIssuedSequence;
using Phase = MakemitAGA.ActiveRagdollLab.Physics.FootLandingOpportunityAudit.Phase;

namespace MakemitAGA.ActiveRagdollLab.Physics
{
    // A hypothetical ordinary entry has no collider, callback or impulse. Copy the last
    // free pose and continue ordinary feedback only while the measured shoe remains free.
    internal sealed class RightShoeLoadFollow
    {
        internal readonly int Seed,Entry,Eighths;
        internal readonly Replay.Timing Timing;
        internal readonly PhysicsStepContext EntryStep;
        internal readonly SourceStepContext EntrySource;
        internal string End { get; private set; }
        private readonly bool _native;
        private Rot.State _pose;
        private Replay.Translation _move;
        private Rot.Solve _solve,_nativeSolve;
        private int _issued,_stop,_strong,_streak,_longest,_firstReady,_two;
        private const int Limit=96;
        private readonly List<(int local,float min,float pred,float gap,float ray,string gate,int streak)> _rows=new();

        internal RightShoeLoadFollow(Replay.Timing timing,int seed,in Tick t,Replay.Lane lane)
        {
            Timing=timing;Seed=seed;Entry=t.Local;EntryStep=t.Step;EntrySource=t.Source.Clock;Eighths=lane.Eighths;
            _native=lane.Mode==Replay.Policy.Native;
            _pose=lane.Pose;_move=lane.Move;
        }

        // Same PRE velocities and all eight corners used by CaptureEntryGeometryAt.
        // This is the load gate's constant-velocity forecast, distinct from the FOR_N motor solve.
        internal static float AdmissionPrediction(in RightKneePivot.Frame box,Vector3 ankle,Quaternion rotation,
            Vector3 com,Vector3 velocity,Vector3 angular)
        {
            float min=float.PositiveInfinity;
            float top=box.FloorCenter.y+box.FloorHalf.y;
            for (int x=-1;x<=1;x+=2)
                for (int y=-1;y<=1;y+=2)
                    for (int z=-1;z<=1;z+=2)
                    {
                        var offset=box.Center+new Vector3(x*box.Half.x,y*box.Half.y,z*box.Half.z);
                        var point=ankle+rotation*offset;
                        var speed=velocity+Vector3.Cross(angular,point-com);
                        min=MathF.Min(min,point.y+speed.y*box.Dt-top);
                    }
            return min;
        }
        private static bool InLoadBand(float y) => y>=-StanceLoadAdmission.MaxPenetrationMeters && y<=StanceLoadAdmission.MaxGapMeters;
        internal static string GeometryGate(in RightKneePivot.Frame box,Vector3 ankle,Quaternion rotation,Vector3 up,
            float min,float pred,float gap,out float ray)
        {
            bool inside=FootBoxGeometry.Inside(ankle,rotation,box.Center,box.Half,box.FloorCenter,box.FloorHalf);
            var five=Seq.Five(box,ankle,rotation,up);
            ray=MathF.Abs(five.Center)+five.Spread*.5f;
            return !five.WithinIdentity?"CandidateIdentityLost":!(ray<=FootGaitEvidence.StanceHeight)?"CandidateStanceLost":
                !inside?"Footprint":!InLoadBand(min)?"CurrentHeight":
                !InLoadBand(pred)?"PredictedHeight":gap>StanceLoadAdmission.MaxAnchorMeters?"AnchorGap":"Ready";
        }
        private string Measure(in Tick t,Frame f)
        {
            var box=f.Pose.Box;
            var ankle=_native?t.Foot:_move.Position+Rot.Ankle(f.Pose.Com,t.Foot,box.FootR,_pose.FootR);
            var lower=_native?t.Lower:Rot.Ankle(f.LowerCom,t.Lower,f.LowerR,_pose.LowerR);
            float gap=(ankle-lower).magnitude;
            float min=RightFootTorqueForecast.Clearance(box,ankle,_pose.FootR);
            float pred=AdmissionPrediction(box,ankle,_pose.FootR,f.Pose.Com+_move.Position,f.Pose.Velocity+_move.Velocity,_pose.FootW);
            if (!float.IsFinite(pred) || !float.IsFinite(min) || !float.IsFinite(gap)) return "MissingCornerMotion";
            if (gap>=FootContactGeometryLimits.AnchorValidityMeters || (t.Foot-t.Lower).magnitude>=FootContactGeometryLimits.AnchorValidityMeters)
                return "HardAnkleGap";
            string gate=GeometryGate(box,ankle,_pose.FootR,f.Up,min,pred,gap,out var ray);
            _streak=gate=="Ready"?_streak+1:0;
            _longest=Math.Max(_longest,_streak);
            if (_streak==1 && _firstReady==0) _firstReady=t.Local;
            _rows.Add((t.Local,min,pred,gap,ray,gate,_streak));
            if (gate=="CandidateIdentityLost" || gate=="CandidateStanceLost") return gate;
            if (_streak<StanceLoadAdmission.ReadySamples) return null;
            _two=t.Local;return "TwoFreeGeometrySteps";
        }

        internal void Read(in Tick t,Frame f,bool free)
        {
            if (End!=null) return;
            bool seed=t.Local==Entry && _issued==0;
            if (!seed && (_issued==0 || t.Local!=_issued+1)) { Stop("ClockDiscontinuity",t.Local);return; }
            if (!free) { Stop(t.Active?"NativeFormal":t.Precontact?"NativePrecontact":"Constrained",t.Local);return; }
            if (!seed)
            {
                if (Replay.SpeedAt(t)==Replay.Speed.Unknown) { Stop("MissingSource",t.Local);return; }
                if (t.Phase!=Phase.Stance || !Replay.SourceSpeed(t)) { Stop("SourceReleased",t.Local);return; }
                if (!t.Full || !t.RightIdentity.Observed || t.RightIdentity.Collider!=t.Floor)
                { Stop("MissingSelectedGround",t.Local);return; }
                if (!Seq.Strong(t)) { Stop("NativeStanceLost",t.Local);return; }
                _strong++;
                if (!t.QualifiedIdentity) { Stop("NativeIdentityLost",t.Local);return; }
            }
            if (f?.Geometry!=true || !f.Matches(t) || !Seq.SameProbes(t,Seq.Five(f.Pose.Box,t.Foot,f.Pose.Box.FootR,f.Up)))
            { Stop("MissingSameSurfacePose",t.Local);return; }
            if (!seed)
            {
                if (!(Rot.NativeCornerError(_nativeSolve,f)<=LandingFootTraction.LandingMargin) ||
                    !(MathF.Abs(t.BoxMin-_nativeSolve.PredictedBox)<=LandingFootTraction.LandingMargin))
                { Stop("NativeEndpointMismatch",t.Local);return; }
                if (_native) _pose=Rot.State.Native(f);
                else
                {
                    string close=Rot.CloseSolve(_solve,f,out _pose);
                    if (close!=null) { Stop(close,t.Local);return; }
                }
                string outcome=Measure(t,f);
                if (outcome!=null) { Stop(outcome,t.Local);return; }
                if (t.Local-Entry>=Limit) { Stop("EvidenceLimit",t.Local);return; }
            }
            string issue=Rot.VerifyNative(f);
            if (issue==null) issue=Rot.IssueVerified(f,Rot.State.Native(f),false,0,out _nativeSolve);
            if (issue==null && !_native) issue=_move.Advance(f,_pose,out _);
            if (issue==null && !_native) issue=Rot.IssueVerified(f,_pose,false,Eighths,_move.Position,out _solve);
            if (issue!=null) { Stop(issue,t.Local);return; }
            _issued=t.Local;
        }
        internal void Stop(string reason,int local)
        {
            if (End!=null) return;
            End=reason;_stop=local;
        }
        internal void Append(StringBuilder b,int origin,int control)
        {
            string result=End switch { "TwoFreeGeometrySteps"=>"TwoObserved", "SourceReleased" or "NativeStanceLost" or "NativeIdentityLost" or
                "CandidateIdentityLost" or "CandidateStanceLost"=>"BoutEndedBeforeTwo", "NativeFormal" or "NativePrecontact" or "Constrained"=>"PhysicalBoundary",
                _=>"Incomplete" };
            b.Append("\nRIGHT_SHOE_LOAD_FOLLOW_WINDOW_V042280/origin-seed-entry-eighths=").Append(origin).Append('|').Append(Seed).Append('|').Append(Entry).Append('|').Append(Eighths)
                .Append("/timing=").Append(Timing).Append("/nativeControl=").Append(control)
                .Append("/followingStrong-measured-longestRun-firstReady-secondReady=").Append(_strong).Append('|').Append(_rows.Count).Append('|')
                .Append(_longest).Append('|').Append(_firstReady).Append('|').Append(_two)
                .Append("/twoStepResult=").Append(result).Append("/end-local=").Append(End??"Open").Append('|').Append(_stop).Append("/evidence=FREE_GEOMETRY_ONLY");
            foreach (var r in _rows)
                b.Append("\nRIGHT_SHOE_LOAD_FOLLOW_GEOMETRY_V042280/origin-seed-entry-eighths-local=").Append(origin).Append('|').Append(Seed).Append('|')
                    .Append(Entry).Append('|').Append(Eighths).Append('|').Append(r.local).Append("/timing=").Append(Timing)
                    .Append("/min-cornerPrediction-ankleGapMm=").Append(Mm(r.min)).Append('|').Append(Mm(r.pred)).Append('|').Append(Mm(r.gap))
                    .Append("/maxAbsRayMm=").Append(Mm(r.ray)).Append("/gate-streak=").Append(r.gate).Append('|').Append(r.streak);
        }
        private static string Mm(float v)=>RightFormalLoadAudit.Number(1000d*v);
    }
}
