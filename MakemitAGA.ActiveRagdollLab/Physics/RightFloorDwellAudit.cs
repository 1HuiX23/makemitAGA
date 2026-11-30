using System;
using System.Collections.Generic;
using System.Text;
using Tick = MakemitAGA.ActiveRagdollLab.Physics.BilateralFootTransitionTrace.Tick;
using Trace = MakemitAGA.ActiveRagdollLab.Physics.BilateralFootTransitionTrace;
using Phase = MakemitAGA.ActiveRagdollLab.Physics.FootLandingOpportunityAudit.Phase;
using Point = MakemitAGA.ActiveRagdollLab.Physics.RightLandingCoordination.Point;
using Frame = MakemitAGA.ActiveRagdollLab.Physics.RightReleaseIssuedSequence.Receipt;

namespace MakemitAGA.ActiveRagdollLab.Physics
{
    // A prospective near-ground signal captures numeric receipts only. The four
    // conditional entry paths are evaluated at report time, outside the physics step.
    internal sealed partial class RightFloorDwellAudit
    {
        internal enum Signal { None, Early, Direct }
        internal const int MaxRows = 16;
        private const double FollowSeconds = 2d;
        private readonly List<Window> _windows = new();
        private RightLandingDwell _identity;
        private (int Epoch,int Root,int Shoe) _blockedOwner;
        private int _seen, _direct, _omitted;
        private Window _follow;
        internal bool Following => _follow != null;
        internal bool Capturing => Following && _follow.DetailEnd == null;

        private sealed class Window
        {
            internal Point Seed, Formal;
            internal RightFormalLoadAudit.Start Kind;
            internal RightLandingDwell Prior;
            internal Signal Trigger;
            internal float IssuedBottom;
            internal int LevelEighths => Trigger==Signal.Direct ? 5 : 6;
            internal int Count, FirstMiss, FirstPreview;
            internal double Elapsed;
            internal string DetailEnd, OutcomeEnd, FormalMotion;
            internal readonly Sample[] Rows = new Sample[MaxRows];
        }

        private readonly struct Sample
        {
            internal readonly Frame Frame;
            internal readonly FootGaitEvidence Gait;
            internal readonly Phase Phase;
            internal readonly FootGroundIdentityReading Ground;
            internal readonly bool NativeInside, NativeQualified, Miss, HasEntry, NativeHeld, NativeReady, NativeConfirmed;
            internal Sample(in Tick t, Frame frame)
            {
                Frame=frame.Snapshot(); Gait=t.Gait; Phase=t.Phase; Ground=t.RightIdentity;
                NativeInside=t.Inside; NativeQualified=t.QualifiedIdentity; Miss=t.Miss;
                HasEntry=RightPostPrecontactReplay.HasEntry(t); NativeHeld=t.Entry.IdentityHeld;
                NativeReady=t.Entry.LegacyReady; NativeConfirmed=t.Entry.Confirmed;
            }
        }

        // Select from the command already issued on this PRE. Repeating its displacement
        // only supplies an early warning. The replay and real entry each check their own geometry.
        internal static Signal Classify(in Tick t, Frame f)
        {
            if (t.Motion!="STEADY" || t.Phase!=Phase.Stance || t.Gait.Stance || t.Active || t.Precontact ||
                t.PendingMiss || t.Miss || t.RightOpenDepth!=0 || !CurrentFloor(t) ||
                f?.Predicted!=true || !f.Geometry || !f.Matches(t) || !t.DescentShoe.Free || f.ApproachPrepared) return Signal.None;
            float h=t.BoxMin, next=f.Issued.Box;
            if (!(h>=RightReleaseDescent.Low && h<=FootContactGeometryLimits.RecoveryMaxGapMeters &&
                float.IsFinite(next) && next<h && f.Pose.Gap>=0f && f.Pose.Gap<=RightReleaseDescent.Radius &&
                t.Gait.Clearance>=0f && t.Gait.Clearance<=FootGroundIdentityReading.MaxCenter)) return Signal.None;
            bool direct=OrdinaryFootEntry.TooDeep(next);
            if (!direct && !OrdinaryFootEntry.TooDeep(next+(next-h))) return Signal.None;
            if (!FootBoxGeometry.Inside(f.Issued.Foot,f.Issued.R,f.Pose.Box.Center,f.Pose.Box.Half,t.RightFloorCenter,t.RightFloorHalf))
                return Signal.None;
            return direct ? Signal.Direct : Signal.Early;
        }

        private static bool CurrentFloor(in Tick t) => t.Step.Valid && t.Source.Clock.Valid &&
            t.Step.Epoch==t.Source.Clock.Epoch && t.Step.SourceSequence==t.Source.Clock.Sequence && t.Full && t.QualifiedIdentity && t.RightIdentity.Qualified &&
            t.RightIdentity.Collider==t.Floor && t.Floor!=0 && t.Age>=0 && t.Age<=StanceLoadAdmission.MaxAgeSeconds;

        private void Close(string reason)
        {
            if (_follow==null) return;
            _follow.DetailEnd ??= reason;
            _follow.OutcomeEnd=reason;
            _follow=null;
        }

        internal void Cut(string reason)
        {
            Close(reason); _identity=default;
        }

        internal void Observe(in Tick previous,in Tick t)
        {
            var p=new Point(t);
            bool adjacent=previous.Local>0 && Trace.Next(previous,t);
            if (!adjacent || !p.SameShape(new Point(previous))) Cut("Discontinuity");
            bool free=!t.Active && !t.Precontact;
            var owner=(t.Step.Epoch,t.Source.Root,t.Body);
            bool newFree=free && (t.Released || t.RightCloseOrigin>0 || (adjacent && previous.Precontact));
            // A gap invalidates credit and the replay. Only a known ownership change
            // can rearm this shoe after its first selected forecast or native miss.
            if (_blockedOwner!=owner || !free || newFree) _blockedOwner=default;
            if (newFree) _identity=default;
            bool population=free && t.Motion=="STEADY" && t.Phase is Phase.Approach or Phase.Stance;
            var prior=_identity;
            _identity.Read(t.Local,t.Step.Dt,population && CurrentFloor(t));

            var w=_follow;
            if (w!=null)
            {
                w.Elapsed+=previous.Step.Dt;
                if (w.Elapsed>FollowSeconds+1e-6) Close("Horizon");
                else
                {
                    if (t.Miss && w.FirstMiss==0) w.FirstMiss=t.Local;
                    if (t.Precontact && w.FirstPreview==0) w.FirstPreview=t.Local;
                    if (!free) w.DetailEnd ??= t.Active ? "NativeFormal" : "NativePrecontact";
                    if (t.Active)
                    {
                        if (!t.Was && t.Ordinary!=t.Recovery && t.EventFloor==t.Floor)
                        {
                            w.Formal=p; w.FormalMotion=t.Motion;
                            w.Kind=t.Ordinary ? RightFormalLoadAudit.Start.Ordinary : RightFormalLoadAudit.Start.Recovery;
                        }
                        Close(w.Formal.Local==0 ? "UnmatchedFormal" : "Formal");
                    }
                }
            }
            if (free && t.Miss) _blockedOwner=owner;
            var frame=t.IssuedShoe;
            var trigger=_blockedOwner==owner ? Signal.None : Classify(t,frame);
            if (trigger!=Signal.None)
            {
                _blockedOwner=owner; _seen++;
                if (trigger==Signal.Direct) _direct++;
                Close("NextLead");
                if (_windows.Count>=Trace.MaxPerSideKind) { _omitted++; return; }
                _follow=new Window { Seed=p, Prior=prior, Trigger=trigger, IssuedBottom=frame.Issued.Box };
                _windows.Add(_follow);
            }
            if (!Capturing) return;
            w=_follow;
            if (!population) { w.DetailEnd="PhaseOrMotionExit"; return; }
            if (frame?.Matches(t)!=true || !frame.Geometry || !frame.Predicted || !t.DescentShoe.Free ||
                frame.Lower!=p.Input.Lower || frame.ApproachPrepared || !p.Fresh)
            { w.DetailEnd="MissingOrOverlappingCommand"; return; }
            w.Rows[w.Count++]=new Sample(t,frame);
            if (w.Count==MaxRows) w.DetailEnd="SampleLimit";
        }

        private static string N(double v) => RightFormalLoadAudit.Number(v);
        internal void Append(StringBuilder b,RightFormalLoadAudit ledger)
        {
            b.Append("\nRIGHT_FLOOR_DWELL_SUMMARY_V042420/seen-saved-omitted=").Append(_seen).Append('|').Append(_windows.Count)
                .Append('|').Append(_omitted).Append("/early-direct=").Append(_seen-_direct).Append('|').Append(_direct)
                .Append("/authority=READ_ONLY");
            foreach (var w in _windows)
            {
                var p=w.Formal;
                b.Append("\nRIGHT_FLOOR_DWELL_WINDOW_V042420/seed=").Append(w.Seed.Local)
                    .Append("/signal-levelEighths=").Append(w.Trigger).Append('|').Append(w.LevelEighths)
                    .Append("/current-issued-repeatMm=").Append(N(1000d*w.Seed.Box.Box)).Append('|').Append(N(1000d*w.IssuedBottom))
                    .Append('|').Append(N(1000d*(w.IssuedBottom+(w.IssuedBottom-w.Seed.Box.Box))))
                    .Append("/epoch-shared-source-root-shoe-shin-floor=").Append(w.Seed.Step.Epoch).Append('|').Append(w.Seed.Step.Sequence)
                    .Append('|').Append(w.Seed.Source.Sequence).Append('|').Append(w.Seed.Root).Append('|').Append(w.Seed.Body)
                    .Append('|').Append(w.Seed.Input.Lower).Append('|').Append(w.Seed.Floor)
                    .Append("/priorStart-priorMs=").Append(w.Prior.Start).Append('|').Append(N(1000d*w.Prior.Seconds))
                    .Append("/rows-detailEnd-outcomeEnd=").Append(w.Count).Append('|').Append(w.DetailEnd??"Open").Append('|').Append(w.OutcomeEnd??"Open")
                    .Append("/firstMiss-preview-formal-motion=").Append(w.FirstMiss).Append('|').Append(w.FirstPreview).Append('|').Append(p.Local)
                    .Append('|').Append(w.FormalMotion??"NA").Append("/actualOutcome-joined-Ns=");
                if (p.Local==0 || ledger?.AppendIntervalLoad(b,p.Step,p.Source,p.Local,p.Root,p.Body,p.Floor,w.Kind)==null)
                    b.Append("Unknown|NA|NA");
                Replay(b,w,false);
                Replay(b,w,true);
            }
        }
    }
}
