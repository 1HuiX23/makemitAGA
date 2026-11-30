using System;
using System.Globalization;
using System.Text;
using UnityEngine;
using MakemitAGA.ActiveRagdollLab.Runtime;
using H = MakemitAGA.ActiveRagdollLab.Physics.LeftHandoffHeight;
using Near = MakemitAGA.ActiveRagdollLab.Physics.RightNearGroundCandidate;
using Audit = MakemitAGA.ActiveRagdollLab.Physics.RightFormalLoadAudit;
using Row = MakemitAGA.ActiveRagdollLab.Physics.RightFormalLoadAudit.Step;
using Frame = MakemitAGA.ActiveRagdollLab.Physics.LeftReleaseContact.Frame;

namespace MakemitAGA.ActiveRagdollLab.Physics
{
    // The post-first policy requires an unmodified Hold on the preceding PRE.
    // Both admission stages use the same right-shoe command owner.
    internal sealed class RightFirstReadyRescue
    {
        internal const float MaxDrop = .0005f;
        internal enum Mode { Off, Observe, Apply }
        internal enum BandScope { Off, NoDirectHandoff, PriorSolve, ForecastMismatch, Qualified }
        internal enum Result { None, Observed, Applied, OwnerUnavailable, WriteFault, PublishFault }
        internal interface IFoot
        {
            bool Owns(in Frame f,Vector3 issued,int expectedReady);
            void AddVertical(float delta);
            void Publish(int local, Vector3 original, Vector3 net);
        }
        internal static Mode ForArm(string arm) => PelvisDynamicReceiverIsolation.IsDynamicHipArm(arm) ? Mode.Apply : Mode.Off;
        internal static bool Safe(Result result) => result != Result.WriteFault && result != Result.PublishFault;
        internal static bool WroteOrAttempted(Result result) => result == Result.Applied || !Safe(result);

        internal readonly struct SeedReceipt
        {
            internal readonly Frame Frame;
            internal readonly Near.Trial Trial;
            internal SeedReceipt(in Frame frame,in Near.Trial trial) { Frame=frame; Trial=trial; }
        }

        internal struct Witness
        {
            internal int Origin, HighCount;
            internal Row High, Choice, Endpoint;
            internal bool HasEndpoint, Additional;
            internal Near.Trial Trial;
            internal Vector3 Original, Net;
            internal float Cap, Selected, FreeMin, FreeProjected;
            internal Result Result;
            internal string Outcome;
        }
        internal readonly Mode Arm, AdditionalMode;
        internal BandScope AdditionalScope { get; private set; }
        private bool _directHandoff, _zeroHistory;
        private readonly Witness[] _saved = new Witness[Audit.WindowLimit];
        private int _kept, _omitted, _windows, _armed, _observed, _applied, _ownerMiss, _faults;
        private int _overSize, _requiresKnee, _missing, _full, _joined, _unknown, _noFull, _zero;
        private int _firstSamples, _verifiedHolds, _naturalNext, _wouldShift;
        private double _signed;
        private Row _row, _previous;
        private H.Input _holdInput;
        private Near.Trial _hold;
        private int _origin, _streak, _watch, _watchCount;
        private bool _consumed, _fullSeen, _visited, _fatal, _sealed, _pendingOutcome;
        private Witness _choice;
        private SeedReceipt? _abovePostCap;
        internal SeedReceipt? AbovePostCapAt(in Frame frame) =>
            _abovePostCap is SeedReceipt candidate && Same(frame,candidate.Frame) ? candidate : null;

        internal RightFirstReadyRescue(Mode mode,Mode additional=Mode.Off)
        { Arm=mode; AdditionalMode=additional; }
        internal bool Tracking => !_sealed && _origin != 0;
        internal Result LastResult => _fatal ? _choice.Result : Result.None;
        internal static bool Same(in Frame a, in Frame b) => a.Local==b.Local && a.Step.Matches(b.Step) &&
            a.Source.Matches(b.Source) && a.Root==b.Root && a.Body==b.Body && a.Floor==b.Floor && a.Continuity==b.Continuity;

        internal void Pre(in Row row, Audit.Start start, RightFootPrecontact.EntryProof proof=default)
        {
            if (_sealed || _fatal || Arm==Mode.Off) return;
            // A duplicate or an older callback into PRE ordering cannot start the window again.
            if (_row.Frame.ClockValid && row.Frame.ClockValid && (row.Frame.Step.Epoch<_row.Frame.Step.Epoch ||
                row.Frame.Step.Epoch==_row.Frame.Step.Epoch && row.Frame.Step.Sequence<_row.Frame.Step.Sequence)) return;
            if (Same(row.Frame,_row.Frame) && row.Formal==_row.Formal && row.Authorized==_row.Authorized) return;
            bool starts=start==Audit.Start.Ordinary || start==Audit.Start.Recovery;
            bool follows=Tracking && row.Frame.Follows(_row.Frame) && row.Frame.Floor!=0 &&
                (!row.Formal || row.Authorized==row.Frame.Floor) && !starts;
            if (Tracking)
            {
                _row.Next=follows ? row.Frame.Local : 0;
                if (_zeroHistory)
                    _zeroHistory=follows && _row.Motion=="STEADY" && RightBeforeFirstAudit.ZeroFormal(_row);
                Settle(row,follows);
                if (follows) _previous=_row;
                if (!follows || !row.Formal) ResetWindow();
            }
            if (!Tracking && start==Audit.Start.Ordinary && row.Motion=="STEADY" && row.Formal &&
                row.Frame.ClockValid && row.Frame.Continuity>0 && row.Frame.Floor!=0 && row.Authorized==row.Frame.Floor)
            {
                _origin=row.Frame.Local; _windows++;
                _directHandoff=AdditionalMode!=Mode.Off && proof.Reason==RightFootPrecontact.End.Handoff &&
                    proof.Matches(row.Frame,row.LinkedPrecontact);
                _zeroHistory=_directHandoff;
            }
            _row=row; _visited=false; _abovePostCap=null; AdditionalScope=BandScope.Off;
            if (!Tracking) return;
            _fullSeen |= row.Full;
            _streak=RightHighClearanceChoice.NativeHigh(row) && !_fullSeen ? _streak+1 : 0;
        }

        internal bool WantsCommands(in PhysicsStepContext step,int local) => Tracking && !_fatal && !_consumed &&
            !_fullSeen && !_visited && _row.Frame.Local==local && _row.Frame.Step.Matches(step) &&
            (_streak>=RightHighClearanceChoice.Required || (_watch!=0 && _previous.Frame.Local==_watch &&
                _previous.Next==local && Near.HasFirst(_row)));

        internal Result Visit(in PhysicsStepContext step,int local,in H.Input input,Mode liveArm,IFoot foot,SeedReceipt? sameStateSeed=null,Mode liveAdditional=Mode.Off)
        {
            if (_fatal) return _choice.Result;
            if (!WantsCommands(step,local)) return Result.None;
            _visited=true;
            int held=_watch, count=_watchCount;
            if (_streak<RightHighClearanceChoice.Required) _firstSamples++;
            _watch=0;
            if (liveArm!=Arm || liveAdditional!=AdditionalMode || input.State!=H.Status.Captured) { _missing++; return Result.None; }
            // The optional seed is returned synchronously by the native audit for this exact PRE.
            // Outside its reporting prefix the actuator evaluates the same law directly.
            var trial=sameStateSeed is SeedReceipt cached && Same(cached.Frame,_row.Frame)
                ? cached.Trial : Near.Plan(_row,input,default,false);
            if (_streak>=RightHighClearanceChoice.Required)
            {
                if (trial.State==Near.Status.Hold && !trial.End.Altered && trial.End.FootY==0f &&
                    trial.End.LowerY==0f && trial.End.FootV==0f && trial.End.LowerV==0f)
                { _watch=local; _watchCount=_streak; _holdInput=input; _hold=trial; _armed++; }
                return Result.None;
            }
            if (held==0 || _previous.Frame.Local!=held || _previous.Next!=local || !Near.HasFirst(_row) ||
                Near.ReadNext(_previous,_holdInput,_hold,_row,input).State!=Near.Status.VerifiedGeometry) return Result.None;
            _verifiedHolds++;
            if (trial.State==Near.Status.Hold) _naturalNext++;
            if (trial.State!=Near.Status.Shift) return Result.None;
            _wouldShift++;
            // Only a downward shoe-COM change within the ordinary three-axis budgets qualifies.
            // A solution moving either shin endpoint requires a different experiment.
            if (trial.End.LowerY!=0f || trial.End.LowerV!=0f || trial.KneeY!=input.Knee.Issued.y)
            { _requiresKnee++; return Result.None; }
            bool withinPostCap=trial.End.FootY<0f && trial.End.FootY>=-MaxDrop;
            if (!withinPostCap) _overSize++;
            Vector3 original=input.Ankle.Issued, net=original;
            net.y=trial.FootY;
            float delta=net.y-original.y;
            if (!(delta<0f) || !float.IsFinite(delta) || !HipPointPairMobility.V(net) ||
                net.magnitude>input.Ankle.Cap+.00001f || net.magnitude>input.Ankle.Selected+.00001f) return Result.None;

            if (!withinPostCap)
            {
                if (!(trial.End.FootY < -MaxDrop && trial.End.FootY >= -RightBeforeFirstAudit.ExpandedMaxDrop))
                    return Result.None;
                _abovePostCap=new SeedReceipt(_row.Frame,trial);
                AdditionalScope=ClassifyAdditional(input,trial);
                if (AdditionalScope!=BandScope.Qualified) return Result.None;
                // A retains the ordinary issuer's slot even if a later native first qualifies at <=0.50 mm.
                if (AdditionalMode==Mode.Observe) return Issue(foot,_row.Frame,original,net,Mode.Observe,1);
            }
            _consumed=true; // Latch before calling Unity. A throwing write must never be retried.
            _choice=new Witness { Origin=_origin, HighCount=count, High=_previous, Choice=_row, Trial=trial, Additional=!withinPostCap,
                Original=original, Net=net, Cap=input.Ankle.Cap, Selected=input.Ankle.Selected,
                FreeMin=input.FreeSole, FreeProjected=input.FreeProjected };
            _pendingOutcome=true;
            var result=Issue(foot,_row.Frame,original,net,Arm,1);
            if (result==Result.OwnerUnavailable)
            {
                _ownerMiss++;
                if (_choice.Additional) _consumed=false; // No call to Unity. Keep the ordinary slot available.
            }
            if (result==Result.Observed) _observed++;
            if (result==Result.Applied || result==Result.PublishFault) _applied++;
            return Safe(result) ? _choice.Result=result : Fail(result);
        }

        private BandScope ClassifyAdditional(in H.Input input,in Near.Trial trial)
        {
            if (AdditionalMode==Mode.Off) return BandScope.Off;
            if (!_directHandoff) return BandScope.NoDirectHandoff;
            // Each preceding formal solve closed at 0/2 with a readable zero. This window's
            // first native 1/2 can be acted on without knowing its future callback.
            if (!_zeroHistory || _row.Motion!="STEADY") return BandScope.PriorSolve;
            if (!RightBeforeFirstAudit.SameShoeCommand(_row,input,trial) ||
                !Near.InBand(trial.Min) || !Near.InBand(trial.Projected) ||
                !(trial.Gap>=0f && trial.Gap<=StanceLoadAdmission.MaxAnchorMeters)) return BandScope.ForecastMismatch;
            return BandScope.Qualified;
        }

        // Both policies amend the same already-issued shoe acceleration. Each caller consumes
        // its one shot before entering Unity, including if the write or publication throws.
        internal static Result Issue(IFoot foot,in Frame frame,Vector3 original,Vector3 net,Mode mode,int expectedReady)
        {
            if (mode==Mode.Off) return Result.None;
            bool owns;
            try { owns=foot!=null && foot.Owns(frame,original,expectedReady); }
            catch { owns=false; }
            if (!owns) return Result.OwnerUnavailable;
            if (mode==Mode.Observe) return Result.Observed;
            try { foot.AddVertical(net.y-original.y); }
            catch { return Result.WriteFault; }
            try { foot.Publish(frame.Local,original,net); }
            catch { return Result.PublishFault; }
            return Result.Applied;
        }
        internal void SuppressAfterEarlyWrite(in PhysicsStepContext step,int local)
        {
            if (Tracking && _row.Frame.Step.Matches(step) && _row.Frame.Local==local)
            { _consumed=true; _watch=0; }
        }

        internal RightReturnHandoff.Write AppliedShoe(in Frame frame) =>
            _choice.Result==Result.Applied && Same(_choice.Choice.Frame,frame)
                ? new RightReturnHandoff.Write(_choice.Additional ? RightReturnHandoff.Owner.FirstReadyAdjacent : RightReturnHandoff.Owner.FirstReady,
                    _choice.Original,_choice.Net.y) : default;

        internal SeedReceipt? AppliedAt(in Frame frame) =>
            _choice.Result==Result.Applied && Same(_choice.Choice.Frame,frame) ? new SeedReceipt(frame,_choice.Trial) : null;

        private Result Fail(Result fault)
        {
            _faults++; _fatal=true; _choice.Result=fault;
            Finish("COMMAND_FAULT"); return fault;
        }
        internal void Callback(in Frame frame,int support,bool preview,string phase,float impulse)
        {
            if (Tracking && !_fatal) Audit.RegisterCallback(ref _row,frame,support,preview,phase,impulse);
        }
        internal void UnmatchedCallback()
        {
            if (Tracking && !_fatal) _row.Rejected++;
        }

        private void Settle(in Row next,bool follows)
        {
            if (!_pendingOutcome) return;
            if (_row.Frame.Local==_choice.Choice.Frame.Local)
            {
                _choice.Choice=_row;
                if (!follows) { Finish("CHOICE_UNCLOSED"); return; }
                _choice.HasEndpoint=true; _choice.Endpoint=next;
                if (!next.Formal) Finish("RELEASE_AT_NEXT_PRE");
                return;
            }
            _choice.Endpoint=_row;
            if (!follows) { Finish("ENDPOINT_UNCLOSED"); return; }
            if (!_row.LoadsKnown || _row.Gate==null) { Finish("ENDPOINT_LOAD_UNKNOWN"); return; }
            if (!_row.Full)
            {
                bool inconsistent=_row.Eligible || _row.Loads==LeftHandoffAudit.Load.Full;
                Finish(inconsistent ? "ENDPOINT_LOAD_INCONSISTENT" : "NO_FULL_LOAD"); return;
            }
            if (!Near.NewlyAdmitted(_row)) { Finish("FULL_GATE_INCONSISTENT"); return; }
            if (!_row.HasReading || _row.Unread!=0 || _row.Exit!=0 || _row.Rejected!=0)
            { Finish("FULL_IMPULSE_UNKNOWN"); return; }
            Finish(_row.Joined ? "FULL_JOINED" : "FULL_NET_ZERO");
        }

        private void Finish(string outcome)
        {
            if (!_pendingOutcome) return;
            _pendingOutcome=false;
            _choice.Outcome=outcome;
            if (_choice.Result==Result.Observed || _choice.Result==Result.Applied)
            {
                if (_choice.HasEndpoint && Near.NewlyAdmitted(_choice.Endpoint)) _full++;
                if (outcome=="FULL_JOINED") { _joined++; _signed+=_choice.Endpoint.Impulse; }
                else if (outcome=="NO_FULL_LOAD" || outcome=="RELEASE_AT_NEXT_PRE") _noFull++;
                else if (outcome=="FULL_NET_ZERO") _zero++;
                else _unknown++;
            }
            if (_kept<_saved.Length) _saved[_kept++]=_choice; else _omitted++;
        }
        private void ResetWindow()
        {
            _origin=_streak=_watch=_watchCount=0; _previous=default;
            _consumed=_fullSeen=_directHandoff=_zeroHistory=false;
        }
        internal void Break(bool seal)
        {
            if (_pendingOutcome)
            {
                if (_choice.Choice.Frame.Local==_row.Frame.Local) _choice.Choice=_row;
                else if (_choice.HasEndpoint) _choice.Endpoint=_row;
                Finish(seal ? "OPEN_AT_STOP" : "READ_FAULT");
            }
            ResetWindow(); _sealed|=seal;
        }

        private static string N(double v) => double.IsFinite(v) ? v.ToString("G9",CultureInfo.InvariantCulture) : "NA";
        private static void Vec(StringBuilder b, Vector3 v) => b.Append(N(v.x)).Append('|').Append(N(v.y)).Append('|').Append(N(v.z));
        private static void Reading(StringBuilder b,in Row r)
        {
            b.Append(r.Frame.Local).Append('|').Append(r.Gate??"NA").Append('|').Append(r.Gate==null ? "NA" : r.Ready.ToString(CultureInfo.InvariantCulture))
                .Append('|').Append(r.Gate==null ? "NA" : r.Eligible.ToString())
                .Append('|').Append(r.LoadsKnown ? ((int)r.Loads).ToString(CultureInfo.InvariantCulture) : "NA")
                .Append('|').Append(N(1000*r.Min)).Append('|').Append(N(1000*r.Pred)).Append('|').Append(N(1000*r.Frame.Gap))
                .Append('|').Append(r.Next).Append('|').Append(r.Enter).Append('|').Append(r.Stay).Append('|').Append(r.Exit)
                .Append('|').Append(r.Nonzero).Append('|').Append(r.Unread).Append('|').Append(r.Rejected).Append('|').Append(r.HasReading ? N(r.Impulse) : "NA");
        }
        internal void Append(StringBuilder b)
        {
            for (int i=0; i<_kept; i++)
            {
                ref var w=ref _saved[i]; var f=w.Choice.Frame;
                b.Append("\nRIGHT_FIRST_READY_SOLVE_V041950/origin-hold-streak-choice=").Append(w.Origin).Append('|')
                    .Append(w.High.Frame.Local).Append('|').Append(w.HighCount).Append('|').Append(f.Local)
                    .Append("/postBand=").Append(w.Additional ? "ADDITIONAL" : "COMMON")
                    .Append("/entry-choiceMotion=STEADY|").Append(w.Choice.Motion).Append("/epoch-shared-source-root-body-floor=")
                    .Append(f.Step.Epoch).Append('|').Append(f.Step.Sequence).Append('|').Append(f.Source.Sequence).Append('|')
                    .Append(f.Root).Append('|').Append(f.Body).Append('|').Append(f.Floor)
                    .Append("/action=").Append(w.Result).Append("/originalXYZ="); Vec(b,w.Original); b.Append("/netXYZ="); Vec(b,w.Net);
                b.Append("/base-selectedCap=").Append(N(w.Cap)).Append('|').Append(N(w.Selected))
                    .Append("/freeMin-predMm=").Append(N(1000*w.FreeMin)).Append('|').Append(N(1000*w.FreeProjected))
                    .Append("/shift-min-pred-gapMm=").Append(N(1000*w.Trial.End.FootY)).Append('|').Append(N(1000*w.Trial.Min))
                    .Append('|').Append(N(1000*w.Trial.Projected)).Append('|').Append(N(1000*w.Trial.Gap))
                    .Append("/holdPRE="); Reading(b,w.High); b.Append("/choicePRE="); Reading(b,w.Choice);
                b.Append("/nextPRE="); if (w.HasEndpoint) Reading(b,w.Endpoint); else b.Append("NA");
                b.Append("/outcome=").Append(w.Outcome).Append("/joinedSignedNs=")
                    .Append(w.Outcome=="FULL_JOINED" ? N(w.Endpoint.Impulse) : "NA");
            }
            b.Append("\nRIGHT_FIRST_READY_SUMMARY_V041950/arm=").Append(Arm).Append("/steadyEntries-armedHolds=")
                .Append(_windows).Append('|').Append(_armed)
                .Append("/nativeFirst-verifiedHold-naturalNext-shift=").Append(_firstSamples).Append('|').Append(_verifiedHolds)
                .Append('|').Append(_naturalNext).Append('|').Append(_wouldShift)
                .Append("/observed-physicalWrites-ownerMiss-commandFaults=")
                .Append(_observed).Append('|').Append(_applied).Append('|').Append(_ownerMiss).Append('|').Append(_faults)
                .Append("/tooLarge-requiresShin-missingCapture=").Append(_overSize).Append('|').Append(_requiresKnee).Append('|').Append(_missing)
                .Append("/immediateFull-closedJoined-signedNs-noFull-unknown=").Append(_full).Append('|').Append(_joined)
                .Append('|').Append(N(_signed)).Append('|').Append(_noFull).Append('|').Append(_unknown)
                .Append("/immediateFullNetZero=").Append(_zero).Append("/saved-omitted=").Append(_kept).Append('|').Append(_omitted).Append("/maxDropMm=").Append(AdditionalMode==Mode.Apply ? "0.90" : "0.5")
                .Append("/tooLargeBasisMm=0.50/directPostBandOpenClosedMm=0.50|0.90/extraMode=").Append(AdditionalMode);
        }
    }
}
