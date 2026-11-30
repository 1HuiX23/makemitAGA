using System;
using System.Globalization;
using System.Text;
using MakemitAGA.ActiveRagdollLab.Runtime;
using UnityEngine;
using Frame = MakemitAGA.ActiveRagdollLab.Physics.LeftReleaseContact.Frame;
using Height = MakemitAGA.ActiveRagdollLab.Physics.LeftHandoffHeight;
using Near = MakemitAGA.ActiveRagdollLab.Physics.RightNearGroundCandidate;
using Sample = MakemitAGA.ActiveRagdollLab.Physics.FootLandingOpportunityAudit.Sample;
using Phase = MakemitAGA.ActiveRagdollLab.Physics.FootLandingOpportunityAudit.Phase;
using Step = MakemitAGA.ActiveRagdollLab.Physics.RightFormalLoadAudit.Step;

namespace MakemitAGA.ActiveRagdollLab.Physics
{
    // Follows the right leg from the target left ordinary entry, so an error that starts
    // before the left release or before right precontact is observable. Owns no actuator.
    internal sealed partial class RightLandingPhaseAudit
    {
        private const float BiasMark = StanceLoadAdmission.MaxAnchorMeters;
        private const int WitnessLimit = 32;
        [Flags]
        private enum Mark { None=0, Start=1, Release=2, Crossing=4, Open=8, Close=16, Stance=32, Follow=64, Decision=128 }
        private enum Readback { Missing, Clock, FloorOrAge, ContactUnknown, Outside, GeometryInBand }
        internal struct Point
        {
            internal Frame Frame;
            internal Phase Gait;
            internal string Motion;
            internal bool Ordinary, Identified, Five, Inside, Strong, Preview, NativeBox, Free, Fresh, Heights;
            internal int PreOrigin;
            internal RightFootPrecontact.End Close;
            internal float Sole, RawSole, GoalSole, Pred, SourceAnkle, Lower, Shoe;
            internal float RawHip, RawKnee, HipReferenceBias, HipBias, KneeGoalBias, KneeBias, GapY, GapXZ;
            internal float Bias => Shoe - SourceAnkle;
        }
        // Only the last already-issued command is needed when a crossing has not happened yet.
        // The full rigid-body forecast is reserved for a marked PRE.
        private struct Issued
        {
            internal Frame Frame;
            internal Vector3 TethersAndCommon, KneeTerms;
            internal RightCallbackAnkle AnkleY;
        }
        private struct Witness
        {
            internal Point Point;
            internal Issued Preceding;
            internal Vector3 EarlierMovement;
            internal Mark Reasons;
            internal bool Captured, FootKnown, LowerKnown, PeerLoaded;
            internal Height.Status Capture;
            internal LeftShinForecast.Status Shin;
            internal Near.Parts Parts;
            internal float FreeSole, FreeProjected, HipRatio, KneeY, AnkleY;
            internal Near.Trial Trial;
            internal int Generation, SeedLocal, Prior, Next, Hits, Unread, Exits, Nonzero, Rejected;
            internal int Upper, LowerBody, Parent, LeftUpper;
            internal LandingPulseWindow.Foot Peer;
            internal float SourceDy, LowerDy, ShoeDy;
            internal bool NextStrong, NextFive;
            internal double Ground;
            internal float NextSole, NextLowerRise, TrialMin, TrialPred, TrialGap;
            internal Readback Read;
        }
        private sealed class Window
        {
            internal Frame Left, Release, FirstRight, OrdinaryEntry, MissedEntry;
            internal Point BeforeEntry, EntryPose;
            internal Rise Rising;
            internal readonly DivergenceTrace Divergence=new DivergenceTrace();
            internal Issued BeforeCommand;
            internal int Origin, Right, Seen, Gaps, Crossings, FirstCross, Count, Omitted;
            internal string End;
            internal readonly RightSwingDescentAudit Descent = new RightSwingDescentAudit();
            internal readonly Witness[] Rows = new Witness[WitnessLimit];
        }
        private readonly Window[] _windows = new Window[LeftHandoffAudit.MaxWindows];
        private Window _active;
        private Point _last, _previous;
        private Frame _lastOpportunity, _terminal;
        private bool _terminalMiss;
        private bool _lastMiss, _sealed, _lastMarked;
        private int _readFaults;
        private Vector3 _lastMovement, _earlierMovement;
        private Issued _issued, _preceding;
        private int _count, _dropped, _pending = -1;
        private Near.Offset _before;
        internal bool Tracking => !_sealed && _active != null;

        private static string N(double v) => double.IsFinite(v) ? v.ToString("G9",CultureInfo.InvariantCulture) : "NA";
        private static string Mm(float v) => N(v * 1000f);
        private static bool SameTrackedBody(in Frame a,in Frame b) => a.Root==b.Root && a.Body==b.Body &&
            a.Floor==b.Floor && a.Continuity==b.Continuity && a.Step.Epoch==b.Step.Epoch;

        internal void Begin(int origin, in Frame left)
        {
            if (_sealed || origin<=0 || !left.ClockValid || left.Floor==0 || left.Continuity<=0) return;
            if (Tracking && _active.Origin==origin && SameTrackedBody(left,_active.Left)) return;
            if (_terminal.ClockValid) FinishOpportunity(); else if (Tracking) Finish("NewLeft");
            if (_count==_windows.Length) { _dropped++; return; }
            _active = new Window { Origin=origin, Left=left };
            _windows[_count++] = _active;
            _lastMovement=_earlierMovement=new Vector3(float.NaN,float.NaN,float.NaN);
            _last = _previous = default; _before=default; _pending=-1; _issued=default; _preceding=default;
        }

        internal void Release(int origin, in Frame left)
        {
            if (!Tracking || origin!=_active.Origin || !left.ClockValid || !SameTrackedBody(left,_active.Left) ||
                left.Step.Sequence<_active.Left.Step.Sequence) return;
            _active.Release=left;
            // The right PRE may precede the left support ledger on this same physics step.
            // Commands are collected after both legs complete, so this PRE is still eligible for capture.
            if (_last.Frame.Step.Matches(left.Step) && RightFormalLoadAudit.IsOppositeOpportunity(left,_last.Frame))
            {
                if (_pending>=0) _active.Rows[_pending].Reasons |= Mark.Release;
                else if (!_lastMarked) RecordWitness(_last, Mark.Release,1,_last.Frame.Local,-1);
            }
            // The two feet can report a same-step release and entry in either order.
            if (_lastOpportunity.Step.Sequence==left.Step.Sequence &&
                RightFormalLoadAudit.IsOppositeOpportunity(left,_lastOpportunity))
                Opportunity(_lastOpportunity,_lastMiss);
        }

        internal void Opportunity(in Frame right,bool miss)
        {
            if (_sealed || !right.ClockValid || (_terminal.ClockValid && _active!=null)) return;
            if (Tracking && right.Step.Epoch<_active.Left.Step.Epoch) return;
            _lastOpportunity=right; _lastMiss=miss;
            if (!Tracking || !_active.Release.ClockValid || right.Step.Sequence<_active.Release.Step.Sequence) return;
            _active.Right=right.Local;
            bool same=RightFormalLoadAudit.IsOppositeOpportunity(_active.Release,right);
            if (!same) { Finish("IdentityBreak"); return; }
            _terminal=right; _terminalMiss=miss;
            if (miss) _active.MissedEntry=right; else RememberApproach(right);
            if (RightFirstReadyRescue.Same(_last.Frame,right) || (_last.Frame.ClockValid && _last.Frame.Step.Sequence>=right.Step.Sequence))
                FinishOpportunity();
        }

        private void FinishOpportunity()
        {
            if (_terminalMiss && _active!=null && RightFirstReadyRescue.Same(_last.Frame,_terminal)) _active.EntryPose=_last;
            Finish(_terminalMiss ? "FirstMiss" : "Ordinary");
        }
        internal void Seal() { if (_terminal.ClockValid) FinishOpportunity(); else Finish("Stop"); _sealed=true; }
        internal void Fault() { _readFaults++; Finish("ReadFault"); }
        private void Finish(string reason)
        {
            if (_active!=null) { _active.Descent.Finish(); _active.End=reason; }
            _terminal=default; _terminalMiss=false; _active=null; _pending=-1; _before=default; _last=default;
        }

        internal void Observe(in Frame right, in Sample s,int origin,bool preview,RightFootPrecontact.End close,Vector3 gap)
        {
            if (!Tracking || !right.ClockValid || !right.Step.Matches(s.Step) || !right.Source.Matches(s.Source) || right.Local!=s.Fixed) return;
            if (_terminal.ClockValid)
            {
                if (right.Step.Epoch<_terminal.Step.Epoch) return;
                if (right.Step.Epoch>_terminal.Step.Epoch || right.Step.Sequence>_terminal.Step.Sequence) { FinishOpportunity(); return; }
                if (right.Step.Sequence==_terminal.Step.Sequence && !RightFirstReadyRescue.Same(right,_terminal)) return;
            }
            if (right.Step.Epoch==_active.Left.Step.Epoch && (right.Step.Sequence<_active.Left.Step.Sequence ||
                _last.Frame.ClockValid && right.Step.Sequence<=_last.Frame.Step.Sequence)) return;
            if (!RightFormalLoadAudit.IsOppositeOpportunity(_active.Left,right))
            { Finish("SourceOrFloorBreak"); return; }
            if (_active.FirstRight.ClockValid && !SameTrackedBody(_active.FirstRight,right))
            { Finish("RightContinuityBreak"); return; }
            if (!_active.FirstRight.ClockValid) _active.FirstRight=right;
            bool floor = s.HeightValid && s.SupportId==right.Floor;
            bool heights = floor && s.AnkleHeightsValid && HipPointPairMobility.V(s.AnkleHeights);
            var p = new Point {
                Frame=right, Ordinary=s.OrdinaryEnabled, Gait=s.Gait, Motion=s.SourcePhase, Preview=preview, Close=close, PreOrigin=origin,
                Free=!s.WasActive && !s.NowActive && !s.FirstMiss && !s.RecoveryEnabled && !s.MissInProgress,
                Heights=heights, Fresh=right.FreshSequence && right.Continuity>0 && right.Age>=0f &&
                    right.Age<=StanceLoadAdmission.MaxAgeSeconds && right.Step.Dt>0f && right.Step.Dt<=.1f,
                Identified=floor && s.Identity, Five=floor && s.FivePoint, Inside=floor && s.FullFootprint,
                NativeBox=floor && !s.SelectedBoxFallback, Strong=s.StrongLanding,
                Sole=floor ? s.Min : float.NaN, Pred=floor && s.VelocityValid ? s.PredictedMin : float.NaN,
                RawSole=floor && s.BoxReferencesValid ? s.RawMin : float.NaN, GoalSole=floor && s.BoxReferencesValid ? s.ControlMin : float.NaN,
                SourceAnkle=heights?s.AnkleHeights.x:float.NaN, Lower=heights?s.AnkleHeights.y:float.NaN, Shoe=heights?s.AnkleHeights.z:float.NaN,
                RawHip=s.ParentReady?s.RawHipY:float.NaN, RawKnee=s.KneeHeightsValid?s.KneeHeights.x:float.NaN,
                HipReferenceBias=s.ParentReady?s.ReferenceHipY-s.RawHipY:float.NaN, HipBias=s.ParentReady?s.ActualHipY-s.RawHipY:float.NaN,
                KneeGoalBias=s.KneeHeightsValid?s.KneeHeights.y-s.KneeHeights.x:float.NaN, KneeBias=s.KneeHeightsValid?s.KneeHeights.z-s.KneeHeights.x:float.NaN,
                GapY=gap.y, GapXZ=MathF.Sqrt(gap.x*gap.x+gap.z*gap.z)
            };
            bool adjacent=right.Follows(_last.Frame);
            _active.Descent.Observe(_last,p,adjacent);
            if (!adjacent && _last.Frame.ClockValid) _active.Gaps++;
            Mark marks=_active.Seen++==0 ? Mark.Start : Mark.None;
            _before=default;
            int generation=1, seed=right.Local, prior=-1;
            if (_pending>=0)
            {
                ref var prev=ref _active.Rows[_pending];
                CloseSolve(ref prev,p,adjacent);
                if (p.Free && prev.Generation==1 && prev.Trial.Issued && prev.Read==Readback.GeometryInBand)
                {
                    marks|=Mark.Follow; generation=2; prior=_pending; seed=prev.SeedLocal; _before=prev.Trial.End;
                }
            }
            _pending=-1;
            if (_active.Release.ClockValid && right.Step.Matches(_active.Release.Step)) marks|=Mark.Release;
            bool measuredPair=adjacent && p.Heights && _last.Heights && p.Fresh && _last.Fresh;
            _preceding=adjacent && RightFirstReadyRescue.Same(_issued.Frame,_last.Frame) ? _issued : default;
            _active.Divergence.Observe(_last,p,measuredPair,_preceding);
            _active.Rising.Observe(_previous,_last,p,measuredPair);
            if (measuredPair && _last.Bias<=BiasMark && p.Bias>BiasMark)
            {
                marks|=Mark.Crossing; _active.Crossings++;
                if (_active.FirstCross==0) _active.FirstCross=right.Local;
            }
            if (preview && (!adjacent || !_last.Preview || origin!=_last.PreOrigin)) marks|=Mark.Open;
            if (close!=RightFootPrecontact.End.None) marks|=Mark.Close;
            if (p.Gait==Phase.Stance && (!adjacent || _last.Gait!=Phase.Stance)) marks|=Mark.Stance;
            if (s.OrdinaryEnabled || s.FirstMiss) marks|=Mark.Decision;
            _earlierMovement=measuredPair ? _lastMovement : new Vector3(float.NaN,float.NaN,float.NaN);
            _lastMovement = measuredPair ? new Vector3(p.SourceAnkle-_last.SourceAnkle,p.Lower-_last.Lower,p.Shoe-_last.Shoe)
                : new Vector3(float.NaN,float.NaN,float.NaN);
            _previous=_last; _last=p; _lastMarked=false;
            if (marks!=Mark.None) RecordWitness(p,marks,generation,seed,prior);
            if (_terminal.ClockValid && RightFirstReadyRescue.Same(right,_terminal))
            {
                if (!_terminalMiss) RememberApproach(right);
                FinishOpportunity();
            }
        }

        private void RecordWitness(in Point p,Mark marks,int generation,int seed,int prior)
        {
            _lastMarked=true;
            if (_active.Count==WitnessLimit) { _active.Omitted++; return; }
            _pending=_active.Count++;
            _active.Rows[_pending]=new Witness { Point=p, Reasons=marks, Generation=generation, SeedLocal=seed, Prior=prior,
                Preceding=_preceding, EarlierMovement=_earlierMovement, SourceDy=_lastMovement.x, LowerDy=_lastMovement.y, ShoeDy=_lastMovement.z,
                FreeSole=float.NaN, FreeProjected=float.NaN, HipRatio=float.NaN, KneeY=float.NaN, AnkleY=float.NaN,
                NextSole=float.NaN, NextLowerRise=float.NaN, TrialMin=float.NaN, TrialPred=float.NaN, TrialGap=float.NaN };
        }

        internal bool WantsIssued(in PhysicsStepContext step,int local) => Tracking && _last.Free &&
            local==_last.Frame.Local && _last.Frame.Step.Matches(step) && !_issued.Frame.Step.Matches(step);

        internal void RecordIssued(in PhysicsStepContext step,in SourceStepContext source,int local,
            Vector3 tethersAndCommon,Vector3 kneeTerms,RightAnkleLandingSequence.Tether tether=default)
        {
            if (!WantsIssued(step,local) || !_last.Frame.Source.Matches(source) ||
                !HipPointPairMobility.V(tethersAndCommon) || !HipPointPairMobility.V(kneeTerms)) return;
            _issued=new Issued { Frame=_last.Frame, TethersAndCommon=tethersAndCommon, KneeTerms=kneeTerms,
                AnkleY=RightCallbackAnkle.Read(tether,local,tethersAndCommon.x,1f) };
        }

        internal bool WantsCommands(in PhysicsStepContext step,int local) => Tracking &&
            (_active.Descent.Wants(step,local) || WantsWitness(step,local));

        private bool WantsWitness(in PhysicsStepContext step,int local) => _pending>=0 &&
            _active.Rows[_pending].Point.Free && _active.Rows[_pending].Point.Frame.Local==local &&
            _active.Rows[_pending].Point.Frame.Step.Matches(step) && !_active.Rows[_pending].Captured;

        internal void Commands(in Height.Input i,in Near.Parts parts)
        {
            if (!Tracking) return;
            _active.Descent.Commands(i,parts,_active.Left.Body);
            if (!WantsWitness(i.Step,i.Local)) return;
            ref var w=ref _active.Rows[_pending];
            ref var p=ref w.Point;
            if (!i.Source.Matches(p.Frame.Source)) return;
            w.Captured=true; w.Capture=i.State; w.Shin=i.Shin;
            w.Parts=parts; w.FootKnown=parts.FootKnown; w.LowerKnown=parts.LowerKnown;
            if (parts.FootKnown) { w.FreeSole=i.FreeSole; w.FreeProjected=i.FreeProjected; w.AnkleY=i.Ankle.Issued.y; }
            if (parts.LowerKnown) w.KneeY=i.Knee.Issued.y;
            if (i.Hips.Known) w.HipRatio=MathF.Max(i.Hips.LeftRatio,i.Hips.RightRatio);
            w.Peer=i.Right.Foot; w.PeerLoaded=i.Right.Loaded;
            w.Upper=i.Upper; w.LowerBody=i.Lower; w.Parent=i.Hips.Parent; w.LeftUpper=i.Hips.Left;
            var state=CandidateEvidence(p,i,_active.Left.Body);
            if (state==Near.Status.Hold && w.Prior>=0)
            {
                ref var seed=ref _active.Rows[w.Prior];
                if (w.Upper!=seed.Upper || w.LowerBody!=seed.LowerBody || w.Parent!=seed.Parent || w.LeftUpper!=seed.LeftUpper ||
                    !w.Peer.Follows(seed.Peer)) state=Near.Status.Identity;
                else if (seed.PeerLoaded && !w.PeerLoaded) state=Near.Status.Peer;
            }
            if (state==Near.Status.Hold)
            {
                var r=new Step { Frame=p.Frame, GapY=p.GapY, GapXZ=p.GapXZ };
                w.Trial=Near.ProjectUnloaded(r,i,_before);
            }
            else w.Trial.State=state;
        }

        private static Near.Status CandidateEvidence(in Point p,in Height.Input i,int leftBody)
        {
            if (!p.Fresh || !p.Heights || !p.NativeBox || !p.Inside || !p.Five || !p.Identified ||
                !float.IsFinite(p.Sole) || !float.IsFinite(p.Pred) || !float.IsFinite(p.GapY) ||
                !float.IsFinite(p.GapXZ) || !float.IsFinite(p.Frame.Gap) || p.Frame.Gap<0f)
                return Near.Status.Evidence;
            return ChainEvidence(p,i,leftBody,false);
        }

        // The commanded chain and opposite-foot receipts are also available in free flight.
        // Missing five-point evidence is admissible only for the airborne numeric model.
        internal static Near.Status ChainEvidence(in Point p,in Height.Input i,int leftBody,bool air,bool endpoint=false)
        {
            if (i.State!=Height.Status.Captured && !(air && i.State==Height.Status.FivePoints) &&
                !(endpoint && i.State==Height.Status.Endpoint)) return Near.Status.MissingReceipt;
            if (i.Foot!=p.Frame.Body || i.Lower==0 || i.Upper==0 || i.Foot==i.Lower || i.Foot==i.Upper ||
                i.Upper==i.Lower || i.Hips.Right!=i.Upper || !HipPointPairMobility.V(i.KneeGap)) return Near.Status.Identity;
            if (!i.Hips.Bounded) return Near.Status.HipBudget;
            var peer=i.Right;
            if (!peer.Foot.Valid || !peer.Foot.Step.Matches(p.Frame.Step) || !peer.Foot.Source.Matches(p.Frame.Source) ||
                peer.Foot.Root!=p.Frame.Root || peer.Foot.Floor!=p.Frame.Floor || peer.Foot.Body==p.Frame.Body || peer.Foot.Body!=leftBody ||
                peer.Loaded && (!peer.Foot.Active || !peer.Geometry || !peer.Inside || !peer.Normal ||
                    !float.IsFinite(peer.Min) || !float.IsFinite(peer.Gap) || peer.Gap<0f || peer.Gap>=FootContactGeometryLimits.AnchorValidityMeters))
                return Near.Status.Peer;
            return Near.Status.Hold;
        }

        internal bool FormalSeed(int origin,in Frame entry,out RightSwingDescentAudit.FormalCursor cursor)
        {
            for (int n=0;n<_count;n++)
            {
                var w=_windows[n];
                if (w.Origin==origin && w.Right==entry.Local && w.End=="Ordinary" &&
                    w.Descent.TryFormal(entry,out cursor)) return true;
            }
            cursor=default; return false;
        }

        internal void UnmatchedPreview()
        {
            if (!Tracking) return;
            _active.Descent.UnmatchedCallback();
            if (_pending>=0 && _active.Rows[_pending].Point.Preview) _active.Rows[_pending].Rejected++;
        }

        internal void PreviewCallback(in Frame receipt,int floor,string phase,float impulse)
        {
            if (!Tracking) return;
            _active.Descent.Callback(receipt,floor,phase,impulse);
            if (_pending<0) return;
            ref var w=ref _active.Rows[_pending];
            if (!w.Point.Preview) return;
            var f=w.Point.Frame;
            if (!f.Step.Matches(receipt.Step) || f.Local!=receipt.Local || !f.Source.Matches(receipt.Source) ||
                f.Body!=receipt.Body || f.Root!=receipt.Root || f.Continuity!=receipt.Continuity || f.Floor!=floor)
            { w.Rejected++; return; }
            if (phase=="EXIT") { w.Exits++; return; }
            if (phase!="ENTER" && phase!="STAY") return;
            w.Hits++;
            if (!float.IsFinite(impulse)) w.Unread++;
            else { w.Ground+=impulse; if (impulse!=0f) w.Nonzero++; }
        }

        private static void CloseSolve(ref Witness w,in Point next,bool adjacent)
        {
            if (!adjacent) { w.Read=Readback.Clock; return; }
            w.Next=next.Frame.Local; w.NextStrong=next.Strong; w.NextFive=next.Five; w.NextSole=next.Sole; w.NextLowerRise=next.Lower-w.Point.Lower;
            if (!w.Trial.Issued) return;
            if (!next.Fresh || !next.Identified || !next.Five || !next.NativeBox || !next.Inside ||
                !float.IsFinite(next.Pred) || !float.IsFinite(next.Sole) || !float.IsFinite(next.GapY) ||
                !float.IsFinite(next.GapXZ) || !next.Heights)
            { w.Read=Readback.FloorOrAge; return; }
            if (w.Trial.End.Altered && w.Point.Preview && (w.Hits==0 || w.Unread!=0 || w.Rejected!=0 || w.Exits!=0 || w.Nonzero!=0))
            { w.Read=Readback.ContactUnknown; return; }
            var e=w.Trial.End;
            w.TrialMin=next.Sole+e.FootY;
            w.TrialPred=next.Pred+e.FootY+e.FootV*next.Frame.Step.Dt;
            float dy=next.GapY+e.FootY-e.LowerY;
            w.TrialGap=MathF.Sqrt(next.GapXZ*next.GapXZ+dy*dy);
            w.Read=Near.InBand(w.TrialMin) && Near.InBand(w.TrialPred) && w.TrialGap<=StanceLoadAdmission.MaxAnchorMeters
                ? Readback.GeometryInBand : Readback.Outside;
        }

        // Optimistic retrospective bound. Both endpoints receive the same vertical position
        // shift, zero change in velocity, and the original shin-to-shoe separation.
        internal static bool PairBound(in Step a,in Step b,out float offset)
        {
            offset=float.NaN;
            if (!b.Frame.Follows(a.Frame) || a.Next!=b.Frame.Local || !PairEndpoint(a) || !PairEndpoint(b)) return false;
            float low=-StanceLoadAdmission.MaxPenetrationMeters-MathF.Min(MathF.Min(a.Min,a.Pred),MathF.Min(b.Min,b.Pred));
            float high=StanceLoadAdmission.MaxGapMeters-MathF.Max(MathF.Max(a.Min,a.Pred),MathF.Max(b.Min,b.Pred));
            if (low>high) return false;
            offset=Math.Clamp(0f,low,high); return true;
        }
        private static bool PairEndpoint(in Step s) => s.Formal && s.LoadsKnown && s.Authorized==s.Frame.Floor && s.Base=="READY" &&
            s.Geometry=="GATE" && !s.GeometryReadFault && s.Inside && s.Strong && s.Identity && s.FivePoints &&
            s.Frame.FreshSequence && s.Frame.Continuity>0 && s.Frame.Step.Dt>0f && s.Frame.Step.Dt<=.1f && s.Frame.Age>=0f && s.Frame.Age<=StanceLoadAdmission.MaxAgeSeconds &&
            s.Frame.Gap>=0f && s.Frame.Gap<=StanceLoadAdmission.MaxAnchorMeters &&
            float.IsFinite(s.Min) && float.IsFinite(s.Pred);

        internal static void AppendPairBound(StringBuilder b,Step[] rows,int start,int count,int seen)
        {
            float best=float.NaN;
            int first=0;
            for (int k=1;k<count;k++)
            {
                ref var a=ref rows[start+k-1]; ref var c=ref rows[start+k];
                if (a.Full) break;
                if (PairBound(a,c,out var offset) && (!float.IsFinite(best) || MathF.Abs(offset)<MathF.Abs(best)))
                { best=offset; first=a.Frame.Local; }
                if (c.Full) break;
            }
            b.Append("/commonOffsetPair-mm-local-prefix-total=").Append(Mm(best)).Append('|').Append(first)
                .Append('|').Append(count).Append('|').Append(seen);
        }

        internal void Append(StringBuilder b)
        {
            b.Append("\nRIGHT_SWING_DESCENT_SUMMARY_V042070/windows-dropped=").Append(_count).Append('|').Append(_dropped)
                .Append("/authority=READ_ONLY/contactSchedule=NATIVE/otherMotion=NATIVE_CONDITIONED/noLoadCredit=True");
            b.Append("\nRIGHT_LANDING_PHASE_SUMMARY_V042060/windows-dropped=").Append(_count).Append('|').Append(_dropped)
                .Append("/readFaults=").Append(_readFaults)
                .Append("/scope=TARGET_LEFT_ORDINARY_TO_NEXT_RIGHT/authority=READ_ONLY/forecast=OTHER_COMMANDS_ROTATION_AND_CONTACT_CONDITIONED/noLoadCredit=True");
            for (int j=0;j<_count;j++)
            {
                var w=_windows[j];
                b.Append("\nRIGHT_LANDING_PHASE_V042060/origin-leftEntry-release-right=").Append(w.Origin).Append('|')
                    .Append(w.Left.Local).Append('|').Append(w.Release.Local).Append('|').Append(w.Right)
                    .Append("/epoch-root-left-floor=").Append(w.Left.Step.Epoch).Append('|').Append(w.Left.Root).Append('|')
                    .Append(w.Left.Body).Append('|').Append(w.Left.Floor).Append("/end=").Append(w.End??"Open")
                    .Append("/samples-breaks-crossings-first=").Append(w.Seen).Append('|').Append(w.Gaps).Append('|').Append(w.Crossings).Append('|').Append(w.FirstCross)
                    .Append("/above5Since-leftCensored=").Append(w.Rising.Start.Frame.Local).Append('|').Append(w.Rising.Censored)
                    .Append("/witnesses-omitted=").Append(w.Count).Append('|').Append(w.Omitted);
                for(int k=0;k<w.Count;k++) AppendWitness(b,w.Origin,w.Rows[k]);
                w.Descent.Append(b,w.Origin,w.Right,w.End=="FirstMiss");
            }
        }

        private static void AppendWitness(StringBuilder b,int origin,in Witness w)
        {
            var p=w.Point;
            b.Append("\nRIGHT_LANDING_PHASE_STEP_V042060/leftOrigin-local-shared-source=").Append(origin).Append('|')
                .Append(p.Frame.Local).Append('|').Append(p.Frame.Step.Sequence).Append('|').Append(p.Frame.Source.Sequence)
                .Append("/rightBody-continuity=").Append(p.Frame.Body).Append('|').Append(p.Frame.Continuity)
                .Append("/marks-gait-strong-five-identity-nativeBox=").Append(w.Reasons).Append('|').Append(p.Gait)
                .Append('|').Append(p.Strong).Append('|').Append(p.Five).Append('|').Append(p.Identified).Append('|').Append(p.NativeBox)
                .Append("/sourceMotion=").Append(p.Motion??"NA")
                .Append("/dt-ageMs=").Append(Mm(p.Frame.Step.Dt)).Append('|').Append(Mm(p.Frame.Age))
                .Append("/preOrigin-active-close=").Append(p.PreOrigin).Append('|').Append(p.Preview).Append('|').Append(p.Close)
                .Append("/hipRef-actual-kneeGoal-actual-shin-shoeBiasMm=").Append(Mm(p.HipReferenceBias)).Append('|').Append(Mm(p.HipBias))
                .Append('|').Append(Mm(p.KneeGoalBias)).Append('|').Append(Mm(p.KneeBias)).Append('|').Append(Mm(p.Lower-p.SourceAnkle)).Append('|').Append(Mm(p.Bias))
                .Append("/precedingSource-shin-shoeDyMm=").Append(Mm(w.SourceDy)).Append('|').Append(Mm(w.LowerDy)).Append('|').Append(Mm(w.ShoeDy))
                .Append("/soleRaw-control-actual-proj-gapMm=").Append(Mm(p.RawSole)).Append('|').Append(Mm(p.GoalSole))
                .Append('|').Append(Mm(p.Sole)).Append('|').Append(Mm(p.Pred)).Append('|').Append(Mm(p.Frame.Gap))
                .Append("/capture=").Append(w.Captured?w.Capture.ToString():"Missing");
            b.Append("/priorIssuedLocal=").Append(w.Preceding.Frame.Local>0?w.Preceding.Frame.Local.ToString(CultureInfo.InvariantCulture):"NA")
                .Append("/priorSource-shin-shoeDyMm=").Append(Mm(w.EarlierMovement.x)).Append('|').Append(Mm(w.EarlierMovement.y)).Append('|').Append(Mm(w.EarlierMovement.z));
            if (w.Preceding.Frame.ClockValid)
            {
                var prior=w.Preceding;
                b.Append("/priorShoe-knee-commonAy=").Append(N(prior.TethersAndCommon.x)).Append('|')
                    .Append(N(prior.TethersAndCommon.y)).Append('|').Append(N(prior.TethersAndCommon.z))
                    .Append("/priorKneeSpring-damper-ffAy=").Append(N(prior.KneeTerms.x)).Append('|')
                    .Append(N(prior.KneeTerms.y)).Append('|').Append(N(prior.KneeTerms.z));
            }
            if (w.Captured)
            {
                b.Append("/shin-peerLoaded-hipMaxRatio=").Append(w.Shin).Append('|').Append(w.PeerLoaded).Append('|').Append(N(w.HipRatio))
                    .Append("/accelKnee-shoeY=").Append(N(w.KneeY)).Append('|').Append(N(w.AnkleY));
                if(w.FootKnown) b.Append("/soleCoast-drive-rotation-free-projMm=").Append(Mm(w.Parts.FootCoast)).Append('|').Append(Mm(w.Parts.FootTether))
                    .Append('|').Append(Mm(w.Parts.SoleRotation)).Append('|').Append(Mm(w.FreeSole)).Append('|').Append(Mm(w.FreeProjected));
                if(w.LowerKnown) b.Append("/shinCoast-common-spring-damper-ff-rotationMm=").Append(Mm(w.Parts.LowerCoast)).Append('|').Append(Mm(w.Parts.LowerCommon))
                    .Append('|').Append(Mm(w.Parts.LowerSpring)).Append('|').Append(Mm(w.Parts.LowerDamper)).Append('|').Append(Mm(w.Parts.LowerFeedforward)).Append('|').Append(Mm(w.Parts.LowerRotation));
                b.Append("/seed-h-trial-read=").Append(w.SeedLocal).Append('|').Append(w.Generation).Append('|').Append(w.Trial.State).Append('|').Append(w.Read);
                if (w.Trial.Issued) b.Append("/shoe-shinOffsetMm=").Append(Mm(w.Trial.End.FootY)).Append('|').Append(Mm(w.Trial.End.LowerY));
            }
            b.Append("/next-sole-shinRiseMm=").Append(w.Next).Append('|').Append(Mm(w.NextSole)).Append('|').Append(Mm(w.NextLowerRise))
                .Append("/nextStrong-five=").Append(w.Next>0?w.NextStrong.ToString():"NA").Append('|').Append(w.Next>0?w.NextFive.ToString():"NA")
                .Append("/trialNextMin-proj-gapMm=").Append(Mm(w.TrialMin)).Append('|').Append(Mm(w.TrialPred)).Append('|').Append(Mm(w.TrialGap))
                .Append("/previewHits-unread-exits-nonzero-Ns=").Append(w.Hits).Append('|').Append(w.Unread).Append('|').Append(w.Exits).Append('|')
                .Append(w.Nonzero).Append('|').Append(w.Hits>w.Unread?N(w.Ground):"NA").Append("/previewRejected=").Append(w.Rejected);
        }
    }
}
