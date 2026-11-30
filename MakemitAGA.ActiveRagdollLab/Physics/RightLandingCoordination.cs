using System;
using System.Collections.Generic;
using System.Text;
using MakemitAGA.ActiveRagdollLab.Runtime;
using UnityEngine;
using Trace = MakemitAGA.ActiveRagdollLab.Physics.BilateralFootTransitionTrace;
using Tick = MakemitAGA.ActiveRagdollLab.Physics.BilateralFootTransitionTrace.Tick;

namespace MakemitAGA.ActiveRagdollLab.Physics
{
    // Five same-clock PRE snapshots per native landmark. A held reference comes only
    // from the first PRE; the two later measurements close that same geometric comparison.
    internal sealed class RightLandingCoordination
    {
        internal enum Landmark { DepthLatch, FirstMiss, Ordinary, FirstReady }
        internal enum Hold { Native, ShinHeight, ShoePose, Both }
        internal struct Input
        {
            internal int Lower, Upper, Parent, Ready;
            internal bool Joints, Gate;
            internal Quaternion Rotation;
            internal Vector3 Up, Angular, KneeDelta;
            internal float ShinVy, HipGap;
        }

        internal struct Point
        {
            internal int Local, Root, Body, Floor, Latch;
            internal PhysicsStepContext Step;
            internal SourceStepContext Source;
            internal RightKneePivot.Frame Box;
            internal Input Input;
            internal Vector3 AnkleVelocity;
            internal FootGroundIdentityReading Identity;
            internal FootLandingOpportunityAudit.Phase Phase;
            internal float Age;
            private Trace.Reference _reference;
            private float _sourceMin;
            private Vector3 _sourceAnkle;
            private Quaternion _sourceRotation;
            // Raw selected-plane projection is only used when formatting a retained row.
            internal float SourceBottom => _reference==Trace.Reference.Entry ? _sourceMin :
                _reference==Trace.Reference.SelectedPlane && PoseKnown && RightFootTorqueForecast.ValidRotation(_sourceRotation) ?
                RightFootTorqueForecast.Clearance(Box,_sourceAnkle,_sourceRotation) : float.NaN;
            internal bool Strong, Five, Qualified, HasEntry, HeldIdentity, LegacyReady, Confirmed, Precontact, Formal;

            internal Point(in Tick t)
            {
                Input=t.Coordination;
                Box=new RightKneePivot.Frame { Dt=t.Step.Dt, Box=t.BoxMin, Center=t.RightPose.Center, Half=t.RightPose.Half,
                    FootR=Input.Rotation, FootAnkle=t.Foot, LowerAnkle=t.Lower, FloorCenter=t.RightFloorCenter, FloorHalf=t.RightFloorHalf };
                Step=t.Step; Source=t.Source.Clock; Local=t.Local; Root=t.Source.Root; Body=t.Body; Floor=t.Floor;
                Age=t.Age; AnkleVelocity=t.Velocity; Phase=t.Phase; Strong=RightReleaseIssuedSequence.Strong(t);
                Five=t.Full; Qualified=t.QualifiedIdentity; Identity=t.RightIdentity;
                HasEntry=RightPostPrecontactReplay.HasEntry(t); HeldIdentity=t.Entry.IdentityHeld;
                LegacyReady=t.Entry.LegacyReady; Confirmed=t.Entry.Confirmed;
                Latch=t.RightOpenDepth; Precontact=t.Precontact; Formal=t.Active;
                _reference=t.RightReference; _sourceMin=t.EntryReferenceValid ? t.SourceMin : float.NaN;
                _sourceAnkle=t.Target; _sourceRotation=t.RightPose.Source;
            }
            internal bool Fresh => Age>=0f && Age<=StanceLoadAdmission.MaxAgeSeconds;
            internal bool PoseKnown => Input.Lower!=0 && Input.Lower!=Body && RightFootTorqueForecast.ValidGeometry(Box);
            internal string Owner => Formal ? "Formal" : Precontact ? "Precontact" : "NoContact";
            internal bool SameOwner(in Point p) => Formal==p.Formal && Precontact==p.Precontact;
            internal bool SameShape(in Point p) =>
                Input.Lower!=0 && Input.Lower==p.Input.Lower &&
                Same(Box.FloorCenter,p.Box.FloorCenter) && Same(Box.FloorHalf,p.Box.FloorHalf) &&
                Same(Box.Center,p.Box.Center) && Same(Box.Half,p.Box.Half) &&
                (!Input.Joints || !p.Input.Joints || (Input.Upper==p.Input.Upper && Input.Parent==p.Input.Parent));

            internal bool NativeProbes()
            {
                if (!Five || !Qualified || !Identity.Qualified || Identity.Collider!=Floor) return false;
                var probes=RightReleaseIssuedSequence.Five(Box,Box.FootAnkle,Box.FootR,Input.Up);
                return probes.OnPlane && MathF.Abs(probes.Center-Identity.Center)<=LandingFootTraction.LandingMargin &&
                    MathF.Abs(probes.Spread-Identity.Spread)<=LandingFootTraction.LandingMargin;
            }
        }

        private static bool Same(Vector3 a,Vector3 b) =>
            HipPointPairMobility.V(a) && HipPointPairMobility.V(b) && (a-b).sqrMagnitude<=1e-12f;

        // Both signs are permitted. This is the exact vertical section of the native
        // 5 mm sphere at measured XZ. Its endpoints are a necessary bound, never a motor command.
        internal static bool ShoeRange(float bottom,Vector3 gap,out float low,out float high)
        {
            low=high=float.NaN;
            if (!float.IsFinite(bottom) || !HipPointPairMobility.V(gap)) return false;
            const double radius=StanceLoadAdmission.MaxAnchorMeters;
            double r2=radius*radius-(double)gap.x*gap.x-(double)gap.z*gap.z;
            if (r2<0d) return false;
            double mid=(double)bottom-gap.y, half=Math.Sqrt(r2);
            low=(float)(mid-half); high=(float)(mid+half);
            return true;
        }

        internal struct Result
        {
            internal string Gate;
            internal bool? EntryBand; // One measured surface and one point in the ordinary height band, independent of the native hold.
            internal float Bottom, Prediction, Gap, Knee, Hip, ShinShift;
        }

        // Translation of the whole lower body and the shoe together preserves the measured
        // ankle gap. Rotation is around the shoe ankle. The upper and pelvis stay measured.
        // Differentiating those holds removes shin point Vy and/or shoe angular velocity.
        // This evaluates geometry; no constraint solver, force or torque is inferred.
        internal static Result Evaluate(in Point seed,in Point p,Hold hold)
        {
            var r=new Result { Gate="MissingPose", Bottom=float.NaN, Prediction=float.NaN, Gap=float.NaN,
                Knee=float.NaN, Hip=float.NaN, ShinShift=float.NaN };
            if (!p.PoseKnown || !seed.PoseKnown || !p.SameShape(seed) || p.Root!=seed.Root || p.Body!=seed.Body ||
                p.Floor!=seed.Floor || p.Step.Epoch!=seed.Step.Epoch) return r;
            bool shin=hold is Hold.ShinHeight or Hold.Both, pose=hold is Hold.ShoePose or Hold.Both;
            var box=p.Box;
            r.ShinShift=shin ? seed.Box.LowerAnkle.y-box.LowerAnkle.y : 0f;
            var delta=Vector3.up*r.ShinShift;
            var ankle=box.FootAnkle+delta;
            var q=pose ? seed.Box.FootR : box.FootR;
            r.Bottom=RightFootTorqueForecast.Clearance(box,ankle,q);
            var gap=box.FootAnkle-box.LowerAnkle;
            r.Gap=gap.magnitude;
            if (p.Input.Joints)
            {
                r.Knee=(p.Input.KneeDelta+delta).magnitude;
                r.Hip=p.Input.HipGap;
            }
            bool surface=p.Fresh && seed.Fresh && p.NativeProbes();
            if (surface)
            {
                var probes=RightReleaseIssuedSequence.Five(box,ankle,q,p.Input.Up);
                r.EntryBand=probes.WithinIdentity && FootBoxGeometry.Inside(ankle,q,box.Center,box.Half,box.FloorCenter,box.FloorHalf) &&
                    !OrdinaryFootEntry.TooDeep(r.Bottom) && r.Bottom<=FootContactGeometryLimits.RecoveryMaxGapMeters;
            }
            var velocity=p.AnkleVelocity;
            if (shin) velocity.y-=p.Input.ShinVy;
            var angular=pose ? Vector3.zero : p.Input.Angular;
            if (!(box.Dt>0f && box.Dt<=StanceLoadAdmission.MaxAgeSeconds) ||
                !HipPointPairMobility.V(velocity) || !HipPointPairMobility.V(angular))
            { r.Gate="MissingMotion"; return r; }
            r.Prediction=RightShoeLoadFollow.AdmissionPrediction(box,ankle,q,ankle,velocity,angular);
            if (!float.IsFinite(r.Prediction)) { r.Gate="MissingMotion"; return r; }
            if (!seed.Fresh || !p.Fresh) r.Gate="SourceAge";
            else if (!surface) r.Gate="NativeIdentityOrProbes";
            else if (!p.Strong || p.Phase!=FootLandingOpportunityAudit.Phase.Stance) r.Gate="NotStrongStance";
            else r.Gate=RightShoeLoadFollow.GeometryGate(box,ankle,q,p.Input.Up,r.Bottom,r.Prediction,r.Gap,out _);
            if (p.Input.Joints && (r.Hip>=HipCharacterJointResponseIsolation.TetherAnchorValidityMeters ||
                p.Input.KneeDelta.magnitude>=KneeCharacterJointResponseIsolation.TetherAnchorValidityMeters ||
                r.Knee>=KneeCharacterJointResponseIsolation.TetherAnchorValidityMeters)) r.Gate="HardJointGap";
            else if (r.Gap>=FootContactGeometryLimits.AnchorValidityMeters) r.Gate="HardAnkleGap";
            else if (r.Gate=="Ready" && !p.Input.Joints) r.Gate="GeometryOnlyJointsUnknown";
            return r;
        }

        private const int Limit=32;
        private sealed class Window
        {
            internal Landmark Kind;
            internal Point Entry;
            internal readonly Point[] Rows=new Point[5]; // Centered on the actual landmark, including both sides.
            internal string End;
        }
        private readonly int[] _seen=new int[4];
        private readonly Window[] _following=new Window[4];
        private readonly List<Window> _windows=new();
        private Point _older,_last,_entry;
        private bool _firstReadySeen;

        private void Open(Landmark kind,in Point p)
        {
            int i=(int)kind;
            if (_following[i]!=null) _following[i].End="NextLandmark";
            _following[i]=null;
            if (++_seen[i]>Limit) return;
            var w=new Window { Kind=kind, Entry=kind is Landmark.Ordinary or Landmark.FirstReady ? _entry : default };
            w.Rows[0]=_older; w.Rows[1]=_last; w.Rows[2]=p;
            _windows.Add(w); _following[i]=w;
        }

        internal void Observe(in Tick previous,in Tick t)
        {
            if (t.Motion!="STEADY")
            {
                if (_last.Local!=0) Cut("MotionChanged");
                return;
            }
            var p=new Point(t);
            if (_last.Local!=0 && (_last.Local!=previous.Local || !Trace.Next(previous,t))) Cut("Discontinuity");
            if (_last.Local!=0 && !_last.SameShape(p)) Cut("BodyFloorOrShapeChanged");
            for (int i=0;i<_following.Length;i++)
            {
                var w=_following[i];
                if (w==null) continue;
                int index=2+p.Local-w.Rows[2].Local;
                if (index is 3 or 4) w.Rows[index]=p;
                if (index==4) { w.End="TwoEndpoints"; _following[i]=null; }
            }
            if (!p.Formal || !t.Was) { _entry=default; _firstReadySeen=false; }
            if (t.RightOpenDepth==t.Local && t.Local>0) Open(Landmark.DepthLatch,p);
            if (t.Miss && !t.Active && t.EventFloor==t.Floor) Open(Landmark.FirstMiss,p);
            if (t.Ordinary && t.Active && !t.Was && !t.Precontact && t.EventFloor==t.Floor)
            {
                _entry=p; Open(Landmark.Ordinary,p);
            }
            if (_entry.Local>0 && !_firstReadySeen && p.Input.Gate && p.Input.Ready==1 && p.Formal)
            {
                Open(Landmark.FirstReady,p); _firstReadySeen=true;
            }
            _older=_last; _last=p;
        }

        internal void Cut(string why)
        {
            for (int i=0;i<_following.Length;i++)
            {
                if (_following[i]!=null) _following[i].End=why;
                _following[i]=null;
            }
            _older=_last=_entry=default; _firstReadySeen=false;
        }

        private static string Mm(float metres) => RightFormalLoadAudit.Number(1000d*metres);

        private static StringBuilder Vector(StringBuilder b,Vector3 v) =>
            b.Append(RightFormalLoadAudit.Number(v.x)).Append(',').Append(RightFormalLoadAudit.Number(v.y)).Append(',').Append(RightFormalLoadAudit.Number(v.z));

        // Emit a retained PRE only once across overlapping landmarks. These are the
        // numeric inputs of the geometric comparison, including on real formal steps.
        private static void AppendInput(StringBuilder b,in Point p)
        {
            var box=p.Box;
            b.Append("\nRIGHT_LANDING_COORD_INPUT_V042360/epoch-shared-local-source=").Append(p.Step.Epoch).Append('|').Append(p.Step.Sequence)
                .Append('|').Append(p.Local).Append('|').Append(p.Source.Sequence).Append("/root-body-lower-floor=").Append(p.Root).Append('|')
                .Append(p.Body).Append('|').Append(p.Input.Lower).Append('|').Append(p.Floor).Append("/poseKnown=").Append(p.PoseKnown);
            if (!p.PoseKnown) return;
            b.Append("/solveDt-sourceTime-sourceDt-age=").Append(RightFormalLoadAudit.Number(box.Dt)).Append('|').Append(RightFormalLoadAudit.Number(p.Source.Time))
                .Append('|').Append(RightFormalLoadAudit.Number(p.Source.Dt)).Append('|').Append(RightFormalLoadAudit.Number(p.Age));
            var q=box.FootR;
            b.Append("/shoeR=").Append(RightFormalLoadAudit.Number(q.x)).Append(',').Append(RightFormalLoadAudit.Number(q.y)).Append(',')
                .Append(RightFormalLoadAudit.Number(q.z)).Append(',').Append(RightFormalLoadAudit.Number(q.w));
            b.Append("/shoe-shinAnkleM=");Vector(b,box.FootAnkle).Append('|');Vector(b,box.LowerAnkle);
            b.Append("/boxCenter-half-floorCenter-half-up=");Vector(b,box.Center).Append('|');Vector(b,box.Half).Append('|');
            Vector(b,box.FloorCenter).Append('|');Vector(b,box.FloorHalf).Append('|');Vector(b,p.Input.Up);
            b.Append("/shoeAnkleV-shoeW-shinAnkleVy=");Vector(b,p.AnkleVelocity).Append('|');Vector(b,p.Input.Angular)
                .Append('|').Append(RightFormalLoadAudit.Number(p.Input.ShinVy));
            b.Append("/upper-parent-kneeDeltaM-hipGapM=");
            if (p.Input.Joints)
            {
                b.Append(p.Input.Upper).Append('|').Append(p.Input.Parent).Append('|');Vector(b,p.Input.KneeDelta)
                    .Append('|').Append(RightFormalLoadAudit.Number(p.Input.HipGap));
            }
            else b.Append("NA");
            p.Identity.Append(b,p.Floor);
        }

        private static void AppendPoint(StringBuilder b,Landmark kind,int at,in Point p)
        {
            if (p.Local==0) return;
            var box=p.Box;
            var gap=box.FootAnkle-box.LowerAnkle;
            var native=Evaluate(p,p,Hold.Native);
            bool section=ShoeRange(native.Bottom,gap,out float low,out float high);
            b.Append("\nRIGHT_LANDING_COORD_STEP_V042360/kind-at-local=").Append(kind).Append('|').Append(at).Append('|').Append(p.Local)
                .Append("/shared-source-ageMs=").Append(p.Step.Sequence).Append('|').Append(p.Source.Sequence).Append('|').Append(Mm(p.Age))
                .Append("/owner-phase=").Append(p.Owner).Append('|').Append(p.Phase)
                .Append("/qualified-five-entry-held-legacy-confirmed=").Append(p.Qualified).Append('|').Append(p.Five).Append('|').Append(p.HasEntry)
                .Append('|').Append(p.HasEntry?p.HeldIdentity.ToString():"NA").Append('|').Append(p.HasEntry?p.LegacyReady.ToString():"NA")
                .Append('|').Append(p.HasEntry?p.Confirmed.ToString():"NA")
                .Append("/depth-ready=").Append(p.Latch).Append('|').Append(p.Input.Gate?p.Input.Ready.ToString():"NA")
                .Append("/raw-bottom-prediction-shinHeight-leverMm=").Append(Mm(p.SourceBottom)).Append('|').Append(Mm(native.Bottom))
                .Append('|').Append(Mm(native.Prediction)).Append('|').Append(Mm(box.LowerAnkle.y-(box.FloorCenter.y+box.FloorHalf.y)))
                .Append('|').Append(Mm(native.Bottom+(box.FloorCenter.y+box.FloorHalf.y)-box.FootAnkle.y))
                .Append("/ankle-gapY-gapXZ-knee-hipMm=").Append(Mm(native.Gap)).Append('|').Append(Mm(gap.y))
                .Append('|').Append(Mm(MathF.Sqrt(gap.x*gap.x+gap.z*gap.z))).Append('|').Append(Mm(native.Knee)).Append('|').Append(Mm(native.Hip))
                .Append("/shoeRange=").Append(section?"Section":p.PoseKnown?"LateralOutside":"Unavailable")
                .Append("/lowest-highestMm=").Append(Mm(low)).Append('|').Append(Mm(high)).Append("/gate=").Append(native.Gate);
        }

        private static void AppendLane(StringBuilder b,Window w,int seedIndex,Hold hold)
        {
            ref readonly var seed=ref w.Rows[seedIndex];
            if (seed.Local==0) return;
            b.Append("\nRIGHT_LANDING_COORD_PAIR_V042360/kind-at-seed=").Append(w.Kind).Append('|').Append(w.Rows[2].Local).Append('|').Append(seed.Local)
                .Append("/hold=").Append(hold);
            int ready=0;
            bool intact=true, bothRows=true;
            bool startChecked=seed.PoseKnown && seed.Fresh && seed.NativeProbes() && seed.Input.Joints &&
                seed.Input.HipGap<HipCharacterJointResponseIsolation.TetherAnchorValidityMeters &&
                seed.Input.KneeDelta.magnitude<KneeCharacterJointResponseIsolation.TetherAnchorValidityMeters &&
                (seed.Box.FootAnkle-seed.Box.LowerAnkle).magnitude<FootContactGeometryLimits.AnchorValidityMeters;
            for (int h=1;h<=2;h++)
            {
                ref readonly var p=ref w.Rows[seedIndex+h];
                b.Append(h==1?"/h1=":"/h2=");
                if (p.Local==0) { b.Append("NA"); bothRows=false; continue; }
                var r=Evaluate(seed,p,hold);
                intact &= p.SameOwner(seed);
                if (r.Gate=="Ready") ready++;
                b.Append(p.Local).Append('|').Append(r.Gate).Append('|').Append(Mm(r.Bottom)).Append('|').Append(Mm(r.Prediction))
                    .Append('|').Append(Mm(r.ShinShift)).Append('|').Append(Mm(r.Knee)).Append('|').Append(r.EntryBand?.ToString()??"NA");
            }
            b.Append("/sameOwnerPair=").Append(bothRows?intact.ToString():"NA").Append("/seedJointsAndSurfaceChecked=").Append(startChecked)
                .Append("/twoCheckedGeometry=").Append(bothRows && intact && startChecked && ready==2);
        }

        internal void Append(StringBuilder b,RightFormalLoadAudit ledger)
        {
            b.Append("\nRIGHT_LANDING_COORD_SUMMARY_V042360/seenDepth-miss-ordinary-firstReady=");
            for (int i=0;i<_seen.Length;i++) { if (i>0) b.Append('|'); b.Append(_seen[i]); }
            b.Append("/limitPerKind=").Append(Limit).Append("/saved=").Append(_windows.Count).Append("/authority=KINEMATIC_ONLY");
            var printed=new HashSet<(int Epoch,int Shared)>();
            foreach (var w in _windows)
            {
                ref readonly var at=ref w.Rows[2];
                b.Append("\nRIGHT_LANDING_COORD_WINDOW_V042360/kind-at=").Append(w.Kind).Append('|').Append(at.Local)
                    .Append("/epoch-shared-source-root-body-lower-floor=").Append(at.Step.Epoch).Append('|').Append(at.Step.Sequence)
                    .Append('|').Append(at.Source.Sequence).Append('|').Append(at.Root).Append('|').Append(at.Body)
                    .Append('|').Append(at.Input.Lower).Append('|').Append(at.Floor)
                    .Append("/end=").Append(w.End??"Open").Append("/ordinaryEntry=").Append(w.Entry.Local)
                    .Append("/actualOutcome-joined-Ns=");
                ref readonly var e=ref w.Entry;
                if (e.Local==0) b.Append("NoNativeEntryAtLandmark|NA|NA");
                else if (ledger?.AppendIntervalLoad(b,e.Step,e.Source,e.Local,e.Root,e.Body,e.Floor,RightFormalLoadAudit.Start.Ordinary)==null)
                    b.Append("Unknown|NA|NA");
                foreach (ref readonly var p in w.Rows.AsSpan())
                {
                    AppendPoint(b,w.Kind,at.Local,p);
                    if (p.Local>0 && printed.Add((p.Step.Epoch,p.Step.Sequence))) AppendInput(b,p);
                }
                for (int seed=0;seed<3;seed++)
                    for (Hold hold=Hold.Native;hold<=Hold.Both;hold++)
                        AppendLane(b,w,seed,hold);
            }
        }
    }
}
