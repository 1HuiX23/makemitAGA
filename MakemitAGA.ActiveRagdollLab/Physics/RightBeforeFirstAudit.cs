using System;
using System.Globalization;
using System.Text;
using UnityEngine;
using MakemitAGA.ActiveRagdollLab.Runtime;
using H = MakemitAGA.ActiveRagdollLab.Physics.LeftHandoffHeight;
using Near = MakemitAGA.ActiveRagdollLab.Physics.RightNearGroundCandidate;
using Rescue = MakemitAGA.ActiveRagdollLab.Physics.RightFirstReadyRescue;
using Audit = MakemitAGA.ActiveRagdollLab.Physics.RightFormalLoadAudit;
using Load = MakemitAGA.ActiveRagdollLab.Physics.LeftHandoffAudit.Load;
using Row = MakemitAGA.ActiveRagdollLab.Physics.RightFormalLoadAudit.Step;
using Frame = MakemitAGA.ActiveRagdollLab.Physics.LeftReleaseContact.Frame;

namespace MakemitAGA.ActiveRagdollLab.Physics
{
    // Select once from the current PRE. The scoped issuer records its action before subsequent solves are read.
    internal sealed partial class RightBeforeFirstAudit
    {
        // A follow receipt is computed at H1, after reading N's solve and before H1's solve.
        // A different seed can share the same PRE but carry a different vertical velocity.
        internal readonly struct FollowReceipt
        {
            internal readonly Frame From, To;
            internal readonly Near.Offset Before;
            internal readonly Near.Trial Trial;
            internal FollowReceipt(in Frame from,in Frame to,in Near.Offset before,in Near.Trial trial)
            { From=from; To=to; Before=before; Trial=trial; }
            internal bool Matches(in Frame from,in Frame to,in Near.Offset before) =>
                Rescue.Same(From,from) && Rescue.Same(To,to) && Before.Altered==before.Altered &&
                Before.LowerY==before.LowerY && Before.LowerV==before.LowerV &&
                Before.FootY==before.FootY && Before.FootV==before.FootV;
        }
        private enum Stage { Search, Recheck, ReadFirst, ReadSecond, Done }
        private struct Window
        {
            internal Frame Entry;
            internal RightFootPrecontact.EntryProof Scope;
            internal Rescue.Result EarlyAction;
            internal bool EarlyChecked, LateDuringReadback, CapControl;
            internal DropBand Band;
            internal SecondStepForecast Forecast;
            internal ContinuationWitness Continuation;
            internal RecheckWitness Recheck;
            internal CoastWitness Coast;
            internal bool ShallowEntry, ShallowChoice, FormalHistoryBroken;
            internal int CleanBefore, AtShallowChoice;
            internal Row ActualFirst, ActualSecond;
            internal int Seen, EndLocal, PriorPrecontact, FirstReady, FirstFull, FirstJoined, Joined, PhysicalAt, UnknownSolves, NativeReadyLoss;
            internal double Signed;
            internal RightHighClearanceChoice High;
            internal bool AdmissionUnknown, Selected, CandidateCoverageLost;
            internal string Decision, End, Result;
            internal Near.Trial Seed, Follow;
            internal Near.Read First, Second;
            internal Row Choice, One, Two;
            internal Vector3 Original;
            internal float Cap, SelectedCap;
        }

        private Window _w;
        private Stage _stage;
        private Row _row, _closed;
        private H.Input _priorInput;
        private bool _visited, _sealed;
        private readonly Window[] _witnesses=new Window[Audit.WindowLimit];
        private int _kept, _omitted, _entries, _selected, _pairs, _physical, _faults, _coverageLost, _losses, _unreviewedPositives;
        // First dimension: selected / untouched. Second: joined / closed without join / unknown / physical.
        private readonly int[,] _outcomes=new int[2,4];
        private readonly int[] _pairOutcomes=new int[4];
        internal bool Tracking => !_sealed && _w.Entry.Local!=0;

        internal void Pre(in Row row,Audit.Start start,RightFootPrecontact.EntryProof entryProof=default)
        {
            if (_sealed) return;
            if (Rescue.Same(_row.Frame,row.Frame) && row.Formal==_row.Formal && row.Authorized==_row.Authorized) return;
            if (_row.Frame.ClockValid && row.Frame.ClockValid && (row.Frame.Step.Epoch<_row.Frame.Step.Epoch ||
                row.Frame.Step.Epoch==_row.Frame.Step.Epoch && row.Frame.Step.Sequence<_row.Frame.Step.Sequence)) return;
            bool entry=start==Audit.Start.Ordinary || start==Audit.Start.Recovery;
            bool valid=row.Frame.ClockValid && row.Frame.Floor!=0 && (!row.Formal || row.Authorized==row.Frame.Floor);
            if (Tracking)
            {
                bool follows=!entry && valid && row.Frame.Follows(_row.Frame);
                CloseSolve(follows ? row.Frame.Local : 0);
                if (!follows || !row.Formal)
                    Finish(!follows ? entry ? "RESTART" : "CLOCK_OR_IDENTITY_BREAK" : row.Life ?? "RELEASE",row.Frame.Local);
            }
            _row=row;
            _visited=false;
            if (!Tracking && valid && row.Formal && row.Frame.Continuity>0 &&
                start==Audit.Start.Ordinary && row.Motion=="STEADY")
            {
                _w=new Window { Entry=row.Frame, PriorPrecontact=row.LinkedPrecontact, Scope=entryProof,
                    ShallowEntry=TracksShallow && entryProof.MatchesShallowExit(row.Frame,row.LinkedPrecontact) &&
                        row.Strong && row.Identity && row.FivePoints && row.Inside && !row.GeometryReadFault && row.Geometry=="ENTRY" };
                _stage=Stage.Search;
                _entries++;
            }
            if (!Tracking) return;
            _w.Seen++;
            if (_w.Coast.Start!=0) _w.Coast.Read(_closed,row,_w.PhysicalAt);
            if (row.Ready==1 && row.Gate!=null && _w.FirstReady==0)
            {
                _w.FirstReady=row.Frame.Local;
                if (Arm==Rescue.Mode.Apply) _w.Forecast.First=row;
            }
            if (row.Full && _w.FirstFull==0) _w.FirstFull=row.Frame.Local;
            if (_stage==Stage.Recheck) { OpenRecheck(row); return; }
            if (_stage!=Stage.Search) return;
            if (row.Gate==null || row.Base==null || !row.LoadsKnown || row.Ready<0)
            {
                _w.AdmissionUnknown=true;
                StopSearch("PRIOR_ADMISSION_UNKNOWN");
            }
            else if (row.Ready>0 || row.Eligible || row.Full)
                StopSearch("NATIVE_ADMISSION_REACHED");
            else
            {
                // Only consecutive eligible STEADY PREs contribute to this streak.
                Row inMotion=row;
                if (row.Motion!="STEADY") inMotion.Strong=false;
                _w.High.Pre(inMotion);
                if (_w.High.MissingNative!=0) StopSearch("HIGH_GEOMETRY_UNKNOWN");
            }
        }

        private void StopSearch(string reason) { _w.Decision=reason; _stage=Stage.Done; }
        internal bool Wants(in PhysicsStepContext step,int local,out bool endpointOnly)
        {
            endpointOnly=_stage==Stage.ReadSecond || (_stage==Stage.ReadFirst &&
                (!_row.LoadsKnown || _row.Loads!=Load.Collider || _row.Eligible));
            return Tracking && !_visited && _row.Frame.Local==local && _row.Frame.Step.Matches(step) &&
                (_stage==Stage.ReadFirst || _stage==Stage.ReadSecond || _stage==Stage.Recheck && _w.Recheck.State==RecheckState.Ready ||
                 _stage==Stage.Search && _w.High.Streak>=RightHighClearanceChoice.Required);
        }
        internal void Visit(in PhysicsStepContext step,int local,in H.Input input,Rescue.SeedReceipt? sameStateSeed,
            FollowReceipt? sameStateFollow=null)
        {
            if (!Wants(step,local,out _)) return;
            _visited=true;
            if (_stage is Stage.Search or Stage.Recheck)
            {
                bool recheck=_stage==Stage.Recheck;
                // Each seed starts from the command and pose of this PRE, with zero carried offset.
                var trial=sameStateSeed is Rescue.SeedReceipt cached && Rescue.Same(cached.Frame,_row.Frame)
                    ? cached.Trial : Near.Plan(_row,input,default,false);
                if (recheck)
                {
                    _w.Recheck.Candidate=trial.State;
                    if (trial.State!=Near.Status.Shift)
                    {
                        if (RightHighClearanceChoice.Incomplete(trial.State)) _w.CandidateCoverageLost=true;
                        EndRecheck(RecheckState.NoShift); return;
                    }
                    _w.Recheck.NextOffset=trial.End.FootY;
                }
                else
                {
                    _w.High.Consider(local,trial.State);
                    if (_w.High.Unread!=0) { StopSearch("EARLIER_CANDIDATE_UNKNOWN"); return; }
                    if (_w.High.Pick==0) return;
                }
                SelectShoe(input,trial,recheck);
                return;
            }

            bool first=_stage==Stage.ReadFirst;
            var read=Near.ReadNext(_closed,_priorInput,first ? _w.Seed : _w.Follow,_row,input);
            if (first) { _w.One=_row; _w.First=read; }
            else { _w.Two=_row; _w.Second=read; }
            if (read.State==Near.Status.GeometryOutside && (Near.HasFirst(_row) || Near.NewlyAdmitted(_row))) _w.NativeReadyLoss++;
            if (read.State!=Near.Status.VerifiedGeometry) { EndPair(first ? "FIRST_READ_CUT" : "SECOND_READ_CUT"); return; }
            if (!first) { EndPair("TWO_CONDITIONAL_PRE"); return; }
            // If H1 already scheduled a physical load, its solve cannot stand in for a free coast.
            if (_row.Full) { EndPair("FIRST_ENDPOINT_ALREADY_LOADED"); return; }
            _w.Follow=sameStateFollow is FollowReceipt follow && follow.Matches(_closed.Frame,_row.Frame,_w.Seed.End)
                ? follow.Trial : Near.Plan(_row,input,_w.Seed.End,false);
            if (_w.Follow.State!=Near.Status.Hold)
            { EndPair(_w.Follow.State==Near.Status.Shift ? "SECOND_COMMAND_REQUIRED" : "COAST_UNAVAILABLE"); return; }
            _priorInput=input;
            _stage=Stage.ReadSecond;
        }
        private void SelectShoe(in H.Input input,in Near.Trial trial,bool recheck)
        {
            _w.Choice=_row; _w.Seed=trial;
            var net=input.Ankle.Issued; net.y=trial.FootY;
            if (input.State!=H.Status.Captured || !input.Ankle.Valid || !input.Knee.Valid ||
                !input.Ankle.InBase || !input.Knee.InBase)
            { _w.CandidateCoverageLost=true; RejectShoe(recheck,"COMMAND_UNKNOWN"); return; }
            if (trial.End.LowerY!=0f || trial.End.LowerV!=0f || trial.KneeY!=input.Knee.Issued.y)
            { RejectShoe(recheck,"REQUIRES_SHIN"); return; }
            float offset=trial.End.FootY;
            string outside=MaxDrop==ExpandedMaxDrop ? "OUTSIDE_0_90_MM" : "OUTSIDE_0_50_MM";
            if (!float.IsFinite(offset) || !(offset<0f))
            { RejectShoe(recheck,outside); return; }
            if (!(net.y<input.Ankle.Issued.y) || !HipPointPairMobility.V(net) ||
                net.magnitude>input.Ankle.Cap+.00001f || net.magnitude>input.Ankle.Selected+.00001f)
            { RejectShoe(recheck,"NET_BUDGET"); return; }
            _w.Original=input.Ankle.Issued; _w.Cap=input.Ankle.Cap; _w.SelectedCap=input.Ankle.Selected;
            bool scoped=_w.Scope.Matches(_w.Entry,_w.PriorPrecontact);
            bool shallow=!recheck && _w.ShallowEntry && !_w.FormalHistoryBroken && _w.CleanBefore>=RightHighClearanceChoice.Required &&
                offset>=-ExpandedMaxDrop && _row.Frame.Gap<=StanceLoadAdmission.MaxAnchorMeters;
            if (shallow || recheck || TracksRecheck && scoped && offset < -ExpandedMaxDrop)
            {
                // Independently validate the original input even when a same-PRE seed was shared.
                if (Near.Evidence(_row,input)!=Near.Status.Hold || Near.CommandEvidence(input)!=Near.Status.Hold ||
                    !float.IsFinite(trial.End.FootV) || !Fits(trial.Min,trial.Projected,trial.Gap) ||
                    shallow && !SameShoeCommand(_row,input,trial))
                { _w.CandidateCoverageLost=true; RejectShoe(recheck,"COMMAND_UNKNOWN"); return; }
            }
            if (offset < -ExpandedMaxDrop)
            {
                if (recheck) EndRecheck(RecheckState.StillOverCap);
                else if (TracksRecheck && scoped && offset>=-Near.MaxShift)
                {
                    _w.Recheck=new RecheckWitness { First=_row.Frame.Local, FirstOffset=offset, State=RecheckState.VerifyOwner };
                    if (TracksShallow) _w.Coast=new CoastWitness(_row,input.Ankle.Drag);
                    _w.Decision=outside; _stage=Stage.Recheck;
                }
                else StopSearch(outside);
                return;
            }
            if (shallow) { _w.ShallowChoice=true; _w.AtShallowChoice=_w.CleanBefore; }
            if (scoped) _w.Band=offset>=-Rescue.MaxDrop ? DropBand.Common : DropBand.Additional;
            if (offset < -MaxDrop)
            {
                _w.CapControl=Setting==Policy.Apply050 && _w.Band==DropBand.Additional;
                StopSearch(outside); return;
            }
            if (recheck)
            {
                _w.Recheck.State=RecheckState.Qualified;
                if (Setting==Policy.ObserveNext090)
                { _w.CapControl=true; StopSearch("RECHECK_CONTROL"); return; }
            }
            _w.Selected=true; _w.Decision=recheck ? "SHOE_ONLY_RECHECK" : "SHOE_ONLY";
            _priorInput=input; _stage=Stage.ReadFirst;
        }

        private void RejectShoe(bool recheck,string reason)
        {
            if (recheck) _w.Recheck.State=RecheckState.InvalidCandidate;
            StopSearch(reason);
        }

        private void EndPair(string reason) { _w.Result=reason; _stage=Stage.Done; }

        internal void NotePhysical(in PhysicsStepContext step,int local,Rescue.Result result)
        {
            if (!Tracking || !Rescue.WroteOrAttempted(result) || local!=_row.Frame.Local ||
                !_row.Frame.Step.Matches(step) || _w.PhysicalAt!=0) return;
            if ((_w.CapControl || _w.EarlyAction==Rescue.Result.Observed) && local>=_w.Choice.Frame.Local && local<=_w.Choice.Frame.Local+2)
                _w.LateDuringReadback=true;
            _w.PhysicalAt=local;
            _w.Coast.Write(local);
            if (_stage==Stage.Recheck) EndRecheck(RecheckState.OtherIntervention);
            // The write affects the solve starting at this PRE. A read already made here remains visible.
            if (_stage==Stage.ReadFirst || _stage==Stage.ReadSecond) EndPair("PHYSICAL_195");
            else if (_stage==Stage.Search) StopSearch("PHYSICAL_195");
        }
        internal void Callback(in Frame receipt,int support,bool preview,string phase,float signedNs)
        {
            if (Tracking) Audit.RegisterCallback(ref _row,receipt,support,preview,phase,signedNs);
        }
        internal void UnmatchedCallback() { if (Tracking) _row.Rejected++; }
        private void CloseSolve(int next)
        {
            if (!_visited && (_stage==Stage.ReadFirst || _stage==Stage.ReadSecond)) EndPair("COMMAND_NOT_VISITED");
            if (!_visited && _stage==Stage.Search && _w.High.Streak>=RightHighClearanceChoice.Required)
            {
                _w.High.Consider(_row.Frame.Local,Near.Status.MissingReceipt);
                StopSearch("EARLIER_CANDIDATE_UNKNOWN");
            }
            if (!_visited && _stage==Stage.Recheck && _w.Recheck.State==RecheckState.Ready)
            { _w.CandidateCoverageLost=true; EndRecheck(RecheckState.MissedCommand); }
            if (next==0 && _stage==Stage.Search) { _w.CandidateCoverageLost=true; StopSearch("CHOICE_CENSORED"); }
            _row.Next=next;
            _closed=_row;
            if (_w.ShallowEntry && !_w.EarlyChecked)
            {
                if (ZeroFormal(_row)) _w.CleanBefore++;
                else _w.FormalHistoryBroken=true;
            }
            CloseForecastRow(_row);
            if (_w.CapControl || _w.EarlyAction is Rescue.Result.Applied or Rescue.Result.Observed)
            {
                // Pre() ends the window on a break, restart or release. These are actual solves
                // on the original foot and floor, including the last solve closed by a release.
                if (_row.Frame.Local==_w.Choice.Frame.Local+1) _w.ActualFirst=_row;
                if (_row.Frame.Local==_w.Choice.Frame.Local+2) _w.ActualSecond=_row;
            }
            if (_w.Selected || _w.CapControl)
            {
                if (_w.Choice.Frame.Local==_row.Frame.Local) _w.Choice=_row;
                else if (_w.One.Frame.Local==_row.Frame.Local) _w.One=_row;
                else if (_w.Two.Frame.Local==_row.Frame.Local) _w.Two=_row;
            }
            if (next==0 || _row.Gate==null || !_row.LoadsKnown || !_row.HasReading || _row.Unread!=0 ||
                _row.Rejected!=0 || _row.Exit!=0) _w.UnknownSolves++;
            if (_row.Joined)
            {
                if (_w.FirstJoined==0) _w.FirstJoined=_row.Frame.Local;
                _w.Joined++; _w.Signed+=_row.Impulse;
            }
        }
        private static int Outcome(in Window w) => w.PhysicalAt!=0 ? 3 : w.Joined!=0 ? 0 : w.UnknownSolves==0 ? 1 : 2;
        private static string OutcomeName(int k,bool early) => k switch { 0=>"JOINED", 1=>"CLOSED_NO_JOIN", 2=>"UNKNOWN", _=>early ? "PHYSICAL_198" : "PHYSICAL_195" };
        private void Finish(string end,int endLocal)
        {
            if (_stage==Stage.ReadFirst || _stage==Stage.ReadSecond) EndPair(end);
            if (_stage==Stage.Recheck) EndRecheck(RecheckState.WindowEnded);
            _w.End=end; _w.EndLocal=endLocal;
            _w.Coast.Close();
            if (_w.Decision==null) _w.Decision=_w.High.Armed==0 ? "NO_THREE_HIGH_PRE" : "NO_FEASIBLE_SHIFT";
            if (_continuationCounts!=null) FinishContinuation();
            CollectActuation(_w);
            int outcome=Outcome(_w), key=_w.Selected ? 1 : 0;
            _outcomes[key,outcome]++;
            if (_w.Selected) _selected++;
            if (_w.Result=="TWO_CONDITIONAL_PRE") { _pairs++; _pairOutcomes[outcome]++; }
            if (_w.PhysicalAt!=0) _physical++;
            _losses+=_w.NativeReadyLoss;
            if (!_w.High.Complete || _w.AdmissionUnknown || _w.CandidateCoverageLost)
            {
                _coverageLost++;
                if (!_w.Selected && outcome==0) _unreviewedPositives++;
            }
            // Store one small report per window. After capacity prefer examples with a selected
            // candidate or an actual intervention; all windows still contribute to the counts.
            if (_kept<_witnesses.Length) _witnesses[_kept++]=_w;
            else
            {
                _omitted++;
                if (HasWitness(_w))
                {
                    int j=_kept-1;
                    while (j>=0 && HasWitness(_witnesses[j])) j--;
                    _witnesses[j>=0 ? j : _kept-1]=_w;
                }
            }
            _w=default;
            _priorInput=default;
            _stage=Stage.Done;
        }
        internal void Break(bool seal)
        {
            if (Tracking)
            {
                CloseSolve(0);
                Finish(seal ? "OPEN_AT_STOP" : "READ_FAULT",0);
            }
            if (!seal) _faults++;
            _sealed=seal;
        }
        private static string N(double v) => double.IsFinite(v) ? v.ToString("G9",CultureInfo.InvariantCulture) : "NA";
        private static string Mm(float v) => N(v*1000f);
        private static void Endpoint(StringBuilder b,in Row row,in Near.Read read)
        {
            b.Append(row.Frame.Local).Append('|').Append(read.State);
            if (row.Frame.Local==0) return;
            b.Append('|').Append(Mm(row.Min)).Append('|').Append(Mm(row.Pred)).Append('|').Append(Mm(row.Frame.Gap))
                .Append('|').Append(Mm(read.Min)).Append('|').Append(Mm(read.Projected)).Append('|').Append(Mm(read.Gap))
                .Append('|').Append(row.Ready).Append('|').Append(row.LoadsKnown ? ((int)row.Loads).ToString() : "NA");
        }
        private static void Solve(StringBuilder b,in Row r)
        {
            if (r.Frame.Local==0) { b.Append("NA"); return; }
            b.Append(r.Frame.Step.Sequence).Append('|').Append(r.Frame.Source.Sequence).Append('|').Append(N(r.Frame.Step.Dt*1000f))
                .Append('|').Append(r.Next).Append('|').Append(r.Enter).Append('|').Append(r.Stay).Append('|').Append(r.Exit)
                .Append('|').Append(r.Unread).Append('|').Append(r.Rejected).Append('|').Append(r.Nonzero).Append('|')
                .Append(r.HasReading ? N(r.Impulse) : "NA");
        }
        internal void Append(StringBuilder b)
        {
            AppendActuation(b);
            for (int j=0;j<_kept;j++)
            {
                ref var w=ref _witnesses[j]; var f=w.Entry;
                b.Append("\nRIGHT_BEFORE_FIRST_WINDOW_V041970/origin-pick-high=").Append(f.Local).Append('|').Append(w.High.Pick)
                    .Append('|').Append(w.High.PickStreak).Append("/epoch-root-body-floor-continuity=").Append(f.Step.Epoch).Append('|')
                    .Append(f.Root).Append('|').Append(f.Body).Append('|').Append(f.Floor).Append('|').Append(f.Continuity)
                    .Append("/seen-unknownSolves-endLocal=").Append(w.Seen).Append('|').Append(w.UnknownSolves).Append('|').Append(w.EndLocal)
                    .Append("/peakHigh-armed-examined-missing=").Append(w.High.Peak).Append('|').Append(w.High.Armed)
                    .Append('|').Append(w.High.Examined).Append('|').Append(w.High.Unread+w.High.MissingNative)
                    .Append("/priorPrecontact=").Append(w.PriorPrecontact).Append("/choice=").Append(w.Decision);
                if (w.High.Pick!=0)
                    b.Append("/feasible-shin-footMm=").Append(Mm(w.Recheck.First!=0 ? 0f : w.Seed.End.LowerY)).Append('|').Append(Mm(w.Recheck.First!=0 ? w.Recheck.FirstOffset : w.Seed.End.FootY));
                if (w.Selected)
                {
                    b.Append("/N-gate-ready-mask-min-pred-gapMm=").Append(w.Choice.Gate).Append('|').Append(w.Choice.Ready)
                        .Append('|').Append((int)w.Choice.Loads).Append('|').Append(Mm(w.Choice.Min)).Append('|')
                        .Append(Mm(w.Choice.Pred)).Append('|').Append(Mm(w.Choice.Frame.Gap));
                    b.Append("/N-shared-source=").Append(w.Choice.Frame.Step.Sequence).Append('|').Append(w.Choice.Frame.Source.Sequence)
                        .Append("/originalXYZ-virtualY-base-selected=").Append(N(w.Original.x)).Append('|').Append(N(w.Original.y)).Append('|')
                        .Append(N(w.Original.z)).Append('|').Append(N(w.Seed.FootY)).Append('|').Append(N(w.Cap)).Append('|').Append(N(w.SelectedCap))
                        .Append("/firstOffsetMm=").Append(Mm(w.Seed.End.FootY)).Append("/H1-local-state-nativeMinPredGap-virtualMinPredGap-ready-mask=");
                    Endpoint(b,w.One,w.First);
                    b.Append("/follow=").Append(w.Follow.State);
                    if (w.Follow.State==Near.Status.Hold) b.Append('|').Append(Mm(w.Follow.End.FootY));
                    b.Append("/H2-local-state-nativeMinPredGap-virtualMinPredGap-ready-mask="); Endpoint(b,w.Two,w.Second);
                    b.Append("/geometry=").Append(w.Result);
                    b.Append("/N-solve="); Solve(b,w.Choice); b.Append("/H1-solve="); Solve(b,w.One);
                }
                b.Append("/nativeFirstReady-firstFull-firstJoined-count-signedNs=").Append(w.FirstReady).Append('|').Append(w.FirstFull)
                    .Append('|').Append(w.FirstJoined).Append('|').Append(w.Joined).Append('|').Append(N(w.Signed))
                    .Append("/actualOutcome=").Append(OutcomeName(Outcome(w),Rescue.WroteOrAttempted(w.EarlyAction))).Append("/physicalAt=").Append(w.PhysicalAt)
                    .Append("/nativeReadyLosses=").Append(w.NativeReadyLoss).Append("/end=").Append(w.End);
            }
            b.Append("\nRIGHT_BEFORE_FIRST_SUMMARY_V041970/steady-selected-twoPRE=").Append(_entries).Append('|').Append(_selected).Append('|').Append(_pairs);
            Counts(b,"/selected-joined-noJoin-unknown-physical=",_outcomes,1);
            Counts(b,"/untouched-joined-noJoin-unknown-physical=",_outcomes,0);
            b.Append("/twoPRE-joined-noJoin-unknown-physical=").Append(_pairOutcomes[0]).Append('|').Append(_pairOutcomes[1])
                .Append('|').Append(_pairOutcomes[2]).Append('|').Append(_pairOutcomes[3]);
            b.Append("/nativeReadyLosses-incompleteChoiceCoverage-physicalWindows-faults=").Append(_losses).Append('|').Append(_coverageLost)
                .Append('|').Append(_physical).Append('|').Append(_faults).Append("/untouchedPositive-reviewed-incomplete=")
                .Append(_outcomes[0,0]-_unreviewedPositives).Append('|').Append(_unreviewedPositives).Append("/witnesses-omitted=").Append(_kept).Append('|')
                .Append(_omitted).Append("/conditionalGeometryOnly=True/noLoadCredit=True");
        }
        private static void Counts(StringBuilder b,string label,int[,] counts,int row) =>
            b.Append(label).Append(counts[row,0]).Append('|').Append(counts[row,1]).Append('|').Append(counts[row,2]).Append('|').Append(counts[row,3]);
    }
}
