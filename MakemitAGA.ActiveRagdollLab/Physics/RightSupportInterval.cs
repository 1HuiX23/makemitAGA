using System;
using System.Collections.Generic;
using System.Text;
using MakemitAGA.ActiveRagdollLab.Runtime;
using UnityEngine;
using Tick = MakemitAGA.ActiveRagdollLab.Physics.BilateralFootTransitionTrace.Tick;
using View = MakemitAGA.ActiveRagdollLab.Physics.BilateralFootTransitionTrace.View;
using Phase = MakemitAGA.ActiveRagdollLab.Physics.FootLandingOpportunityAudit.Phase;

namespace MakemitAGA.ActiveRagdollLab.Physics
{
    // One measured interval per boundary. A timeout inside a formal-release interval has
    // its own origin and may share the same first opportunity. Neither changes the F/R/M ledger.
    internal sealed partial class RightSupportInterval
    {
        private enum Origin { FormalRelease, PrecontactTimeout }
        private const int Limit=BilateralFootTransitionTrace.MaxPerSideKind;
        private readonly List<Window> _windows=new List<Window>();
        private readonly Window[] _open=new Window[2];
        internal bool WantsGeometry => _open[(int)Origin.FormalRelease]!=null;
        internal bool WantsCommand => _open[(int)Origin.FormalRelease]?.Height?.Active==true;
        private readonly int[] _found=new int[2], _unpaired=new int[2];

        private readonly struct Point
        {
            internal readonly PhysicsStepContext Step;
            internal readonly SourceStepContext Source;
            internal readonly int Local, Root, Body, Floor;
            private readonly float _actual, _pred, _raw, _goal, _gap, _tangent, _normal;
            private readonly BilateralFootTransitionTrace.Reference _reference;
            private readonly Phase _phase;
            private readonly bool _strong, _inside, _identity, _formal, _preview, _peerFormal, _peerPreview;
            internal readonly string Motion;

            internal Point(in View view)
            {
                ref readonly var t=ref view.Foot;
                Step=t.Step; Source=t.Source.Clock; Local=t.Local; Root=t.Source.Root; Body=t.Body; Floor=t.Floor;
                _reference=BilateralFootTransitionTrace.ReadRightMinima(t,out _raw,out _goal,out _actual);
                _pred=t.RightPredictionKnown ? t.RightPredicted : float.NaN;
                _gap=(t.Foot-t.Lower).magnitude; _tangent=t.Gait.Tangent; _normal=t.Gait.SignedNormal;
                _phase=t.Phase; Motion=t.Motion; _strong=t.Gait.Stance; _inside=t.Inside; _identity=t.QualifiedIdentity;
                _formal=t.Active; _preview=t.Precontact; _peerFormal=view.OtherActive; _peerPreview=view.OtherPrecontact;
            }

            internal void Append(StringBuilder b,int origin,string at)
            {
                if (Local==0) return;
                b.Append("\nRIGHT_SUPPORT_INTERVAL_STEP_V042170/origin-at-local-shared-source=").Append(origin).Append('|').Append(at)
                    .Append('|').Append(Local).Append('|').Append(Step.Sequence).Append('|').Append(Source.Sequence)
                    .Append("/dtMs=").Append(Mm(Step.Dt)).Append("/gait-strong-identity-inside=").Append(_phase).Append('|')
                    .Append(_strong).Append('|').Append(_identity).Append('|').Append(_inside)
                    .Append("/ref=").Append(_reference).Append("/raw-goal-actual-pred-gapMm=").Append(Mm(_raw)).Append('|')
                    .Append(Mm(_goal)).Append('|').Append(Mm(_actual)).Append('|').Append(Mm(_pred)).Append('|').Append(Mm(_gap))
                    .Append("/sourceTangent-normalMps=").Append(N(_tangent)).Append('|').Append(N(_normal))
                    .Append("/rightFormal-pre-leftFormal-pre=").Append(_formal).Append('|').Append(_preview)
                    .Append('|').Append(_peerFormal).Append('|').Append(_peerPreview);
            }
        }

        private sealed class Window
        {
            internal Origin Kind;
            internal int PreviewOrigin, LastLocal, OffStance, Strong, HeldSteps, NativeDepth;
            internal Vector3 Center, Half;
            internal double Elapsed;
            internal Point Start, BeforeBelow, Below, Event;
            internal string End="Open", Crossing="NotObserved";
            internal bool EarlierOutside;
            internal RightReleaseHeightReplay Height;
            internal RightReleaseDescent Descent;
            internal RightReleaseQualification Qualification;
            internal RightReleaseIssuedSequence Issued;
            internal SourceSpan TailSource;
            internal Point NextFormal;
            internal string NextKind, ControlEnd;
            internal int NativeFirstMiss, FirstPrecontact, ControlLower;
            internal readonly SourceSpan Source=new SourceSpan();

            internal void Observe(in View previous,in View current,FootTransitionSource history)
            {
                ref readonly var t=ref current.Foot;
                LastLocal=t.Local;
                if (!t.Fresh) HeldSteps++;
                if (OffStance==0 && t.Phase!=Phase.Stance) OffStance=t.Local;
                if (Strong==0 && t.Gait.Stance && (t.Phase==Phase.Stance || t.Phase==Phase.Approach)) Strong=t.Local;
                Source.Read(history,t.Source,Center,Half);
                Height?.Observe(t,Source.NearSoFar);
                Descent?.Observe(t,Source.NearSoFar);
                if (!t.Inside) EarlierOutside=true;
                if (Below.Local!=0 || !t.Inside || !OrdinaryFootEntry.TooDeep(BilateralFootTransitionTrace.MeasuredRightMinimum(t))) return;
                Below=new Point(current);
                if (t.Local==Start.Local) { Crossing="AlreadyBelowAtStart"; return; }
                if (!previous.Foot.Inside || EarlierOutside) { Crossing="BelowAfterGap"; return; }
                // The observing pair has already proved adjacent local/shared solves and identity.
                // Only the last PRE above the depth limit can be a prospective command site.
                if (!OrdinaryFootEntry.TooDeep(BilateralFootTransitionTrace.MeasuredRightMinimum(previous.Foot)))
                { BeforeBelow=new Point(previous); Crossing="Crossed"; }
            }
        }

        private readonly RightPostPrecontactAudit _post=new();
        private readonly RightLandingCoordination _coordination=new();
        private readonly RightLandingSpeedReplay _speed=new();
        private readonly RightFreeCrossingAudit _crossing=new();
        private readonly RightFloorDwellAudit _dwell=new();
        internal bool DwellCapturing => _dwell.Capturing;
        internal bool CrossingOpen => _crossing.Tracking || _dwell.Following;
        internal bool CrossingDetail => _crossing.WantsDetail;
        internal bool HasShinRequest => _speed.HasShinRequest || _crossing.HasShinRequest;
        internal bool WantsShin(in PhysicsStepContext step,int local) =>
            _speed.WantsShin(step,local) || _crossing.WantsShin(step,local);
        internal bool AttachShin(in Tick t,in RightShinLandingBudget.Receipt receipt)
        {
            bool legacy=_speed.AttachShin(t,receipt);
            bool crossing=_crossing.AttachShin(t,receipt);
            return legacy || crossing;
        }
        internal bool WantsFreeSegment => _post.WantsFrame;
        private readonly RightReleaseVerticalTrace.FormalHistory _formalHistory=new();
        internal void Observe(in View previous,in View current,FootTransitionSource history)
        {
            ref readonly var t=ref current.Foot;
            _dwell.Observe(previous.Foot,t);
            _crossing.Observe(previous.Foot,t);
            _coordination.Observe(previous.Foot,t);
            _speed.Observe(previous.Foot,t);
            _post.Observe(previous.Foot,t);
            if (previous.Foot.Active) _formalHistory.Add(previous.Foot);
            else _formalHistory.Clear();
            if (t.Released && t.ReleaseReason=="RELEASE_ON_STRONG_STANCE_EXIT")
                Begin(Origin.FormalRelease,0,previous.Foot.Active && previous.Foot.EventFloor==t.Floor &&
                    SamePlane(previous.Foot,t.RightFloorCenter,t.RightFloorHalf),current);
            if (t.RightTimeoutOrigin>0)
                Begin(Origin.PrecontactTimeout,t.RightTimeoutOrigin,previous.Foot.Precontact && previous.Foot.EventFloor==t.Floor &&
                    !t.Active && !t.Precontact && t.RightTimeoutOrigin<t.Local && SamePlane(previous.Foot,t.RightFloorCenter,t.RightFloorHalf),current);

            for (int i=0;i<_open.Length;i++)
            {
                var w=_open[i];
                if (w==null) continue;
                if (!SamePlane(t,w.Center,w.Half))
                { Finish(i,"FloorChanged"); continue; }
                if (t.Local!=w.Start.Local) w.Elapsed+=previous.Foot.Step.Dt;
                if (w.Elapsed>LandingEventHistory.Horizon+1e-6)
                { Finish(i,"Horizon"); continue; }
                w.Observe(previous,current,history);
                string outcome=t.Miss && !t.Active ? "FirstMiss" : t.Ordinary && t.Active ? "Ordinary" :
                    t.Recovery && t.Active ? "Recovery" : null;
                if (outcome!=null)
                { w.Event=new Point(current); w.NativeDepth=t.Miss ? t.NativeDepthLatch : 0; Finish(i,outcome); }
                else if (t.Active) Finish(i,"FormalWithoutEntry");
            }
            ObserveQualification(current,history);
        }

        private static bool SamePlane(in Tick t,Vector3 center,Vector3 half) =>
            half.x>0f && half.y>0f && half.z>0f && (t.RightFloorCenter-center).sqrMagnitude<=1e-12f &&
            (t.RightFloorHalf-half).sqrMagnitude<=1e-12f;

        private void Begin(Origin kind,int preview,bool paired,in View v)
        {
            int i=(int)kind;
            Finish(i,"Superseded");
            if (kind==Origin.FormalRelease) CloseQualification("Superseded");
            if (!paired) { _unpaired[i]++; return; }
            if (++_found[i]>Limit) return;
            var w=new Window { Kind=kind,Start=new Point(v),PreviewOrigin=preview,
                Center=v.Foot.RightFloorCenter,Half=v.Foot.RightFloorHalf };
            if (kind==Origin.FormalRelease)
            {
                w.Height=new RightReleaseHeightReplay();
                w.Descent=new RightReleaseDescent();
                w.Qualification=new RightReleaseQualification();
                w.Issued=new RightReleaseIssuedSequence();
                _formalHistory.CopyTo(w.Issued.Vertical,v.Foot);
                w.ControlLower=v.Foot.DescentShoe.LowerBody;
                _watch=w;
            }
            _windows.Add(w); _open[i]=w;
        }
        private void Finish(int index,string reason)
        {
            if (_open[index]==null) return;
            _open[index].End=reason; _open[index]=null;
        }
        internal void Cut(string reason) { _dwell.Cut(reason); _crossing.Cut(reason); _speed.Cut(reason); _coordination.Cut(reason); _post.Cut(reason); _formalHistory.Clear(); Finish(0,reason); Finish(1,reason); CloseQualification(reason); }

        private static string N(double value) => RightFormalLoadAudit.Number(value);
        private static string Mm(double value) => N(1000d*value);
        internal void Append(StringBuilder b,RightFormalLoadAudit formal)
        {
            _dwell.Append(b,formal);
            _crossing.Append(b,formal);
            _coordination.Append(b,formal);
            _speed.Append(b,formal);
            _post.Append(b,formal);
            b.Append("\nRIGHT_SUPPORT_INTERVAL_SUMMARY_V042170/formal-found-omitted-unpaired=").Append(_found[0]).Append('|')
                .Append(Math.Max(0,_found[0]-Limit)).Append('|').Append(_unpaired[0])
                .Append("/timeout-found-omitted-unpaired=").Append(_found[1]).Append('|').Append(Math.Max(0,_found[1]-Limit))
                .Append('|').Append(_unpaired[1]).Append("/source=RENDER_SHOE_ON_MAIN/authority=READ_ONLY");
            foreach (var w in _windows)
            {
                var s=w.Source;
                b.Append("\nRIGHT_SUPPORT_INTERVAL_WINDOW_V042170/origin=").Append(w.Kind)
                    .Append("/epoch-shared-local-source-root-body-floor=").Append(w.Start.Step.Epoch).Append('|').Append(w.Start.Step.Sequence)
                    .Append('|').Append(w.Start.Local).Append('|').Append(w.Start.Source.Sequence).Append('|').Append(w.Start.Root)
                    .Append('|').Append(w.Start.Body).Append('|').Append(w.Start.Floor).Append("/precontactOrigin=").Append(w.PreviewOrigin)
                    .Append("/end-eventLocal-lastObserved=").Append(w.End).Append('|').Append(w.Event.Local).Append('|').Append(w.LastLocal)
                    .Append("/motionStart-event=").Append(w.Start.Motion??"NA").Append('|').Append(w.Event.Motion??"NA")
                    .Append("/steps-msToEvent=");
                if (w.Event.Local==0) b.Append("NA|NA");
                else b.Append(w.Event.Local-w.Start.Local).Append('|').Append(Mm(w.Elapsed));
                b.Append("/sourceEvidence=").Append(s.Evidence(w.Event.Local!=0)).Append("/sourceGap=").Append(s.Gap??"None")
                    .Append("/renders-first-last-heldFixed=").Append(s.Samples).Append('|').Append(s.FirstSequence)
                    .Append('|').Append(s.LastSequence).Append('|').Append(w.HeldSteps)
                    .Append("/rawMin-maxMm-maxVt-absVnMps=").Append(Mm(s.Min)).Append('|').Append(Mm(s.Max))
                    .Append('|').Append(N(s.MaxTangent)).Append('|').Append(N(s.MaxNormal))
                    .Append("/completedSourceCycles=").Append(s.CompletedCycles)
                    .Append("/firstHigh-lastConfirmedHigh-firstQuiet-lastConfirmedQuietSource=").Append(s.FirstHigh).Append('|')
                    .Append(s.ConfirmedHigh).Append('|').Append(s.FirstQuiet).Append('|').Append(s.ConfirmedQuiet)
                    .Append("/offStance-strongLocal=").Append(w.OffStance).Append('|').Append(w.Strong)
                    .Append("/nativeDepthLatch=").Append(w.NativeDepth)
                    .Append("/crossing-before-below=").Append(w.Below.Local==0 && w.EarlierOutside ? "OutsideCoverage" : w.Crossing).Append('|').Append(w.BeforeBelow.Local)
                    .Append('|').Append(w.Below.Local).Append("/priorFormal-outcome-steps-Ns=");
                string priorLoad="Unknown";
                if (w.Kind==Origin.FormalRelease) priorLoad=AppendLoad(b,formal,w.Start,RightFormalLoadAudit.Start.None); else b.Append("NA|NA|NA");
                b.Append("/nextFormal-outcome-steps-Ns=");
                string nextLoad="NoFormalInWindow";
                if (w.End=="Ordinary" || w.End=="Recovery") nextLoad=AppendLoad(b,formal,w.Event,
                    w.End=="Ordinary" ? RightFormalLoadAudit.Start.Ordinary : RightFormalLoadAudit.Start.Recovery);
                else b.Append("NA|NA|NA");
                w.Start.Append(b,w.Start.Local,"Start");
                w.BeforeBelow.Append(b,w.Start.Local,"BeforeBelow");
                w.Below.Append(b,w.Start.Local,"Below");
                w.Event.Append(b,w.Start.Local,"Decision");
                w.Height?.Append(b,w.Start.Local,w.End,priorLoad,nextLoad);
                w.Descent?.Append(b,w.Start.Local,w.End,priorLoad,nextLoad);
                if (w.Qualification!=null) AppendQualification(b,w,formal);
            }
        }

        private static string AppendLoad(StringBuilder b,RightFormalLoadAudit formal,in Point p,RightFormalLoadAudit.Start entry)
        {
            string outcome=formal?.AppendIntervalLoad(b,p.Step,p.Source,p.Local,p.Root,p.Body,p.Floor,entry);
            if (outcome!=null) return outcome;
            b.Append("Unknown|NA|NA"); return "Unknown";
        }
    }
}
