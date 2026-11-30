using System;
using System.Text;
using UnityEngine;
using MakemitAGA.ActiveRagdollLab.Runtime;
using H = MakemitAGA.ActiveRagdollLab.Physics.LeftHandoffHeight;
using Near = MakemitAGA.ActiveRagdollLab.Physics.RightNearGroundCandidate;
using Rescue = MakemitAGA.ActiveRagdollLab.Physics.RightFirstReadyRescue;

namespace MakemitAGA.ActiveRagdollLab.Physics
{
    internal sealed partial class RightBeforeFirstAudit
    {
        private enum ContinuationState
        {
            Unseen, NoFirst, FirstNotVisited, NoAdjacentWrite, NoDirectHandoff, PriorSolveUnknown,
            Motion, CompetingCommand, MissingInput, NativeHeightInBand, NativeLow, PlanRejected,
            RequiresShin, OutsideCap, CommandMismatch, OwnerUnavailable, WaitingForSecond,
            Released, Discontinuity, Censored, EndpointMissing, DifferentDt, ReadCut, NativeEndpointMismatch,
            GeometryOutside, ConditionalPair, ActualPair, ActualNotAdmitted, WriteFault, PublishFault, Fault
        }

        private struct ContinuationWitness
        {
            internal ContinuationState State;
            internal Rescue.Result Action;
            internal Near.Trial Trial;
            internal Near.Read Read;
            internal bool Planned, Selected, Compared;
            internal int Second;
            internal Vector3 Original, KneeOriginal, FreeAnkle, FreeKnee, MeasuredKnee;
            internal float BaseCap, SelectedCap, KneeCap, KneeSelected, Drag;
            internal RightReturnHandoff.Closure NativeResidual;
        }

        // Only the active H1 needs its command receipt. Sealed reports retain the small witness.
        private H.Input _continuationInput;
        private readonly int[,] _continuationCounts;
        private int _continuationSelected, _continuationSelectedJoined, _continuationH2Joined;

        internal readonly Rescue.Mode ContinuationMode;
        internal static Rescue.Mode ContinuationForArm(string arm) =>
            PelvisDynamicReceiverIsolation.IsDynamicHipArm(arm) ? Rescue.Mode.Apply : Rescue.Mode.Off;

        private int _continuationObserved, _continuationApplied, _continuationOwnerMiss,
            _continuationWriteFaults, _continuationPublishFaults, _continuationH2Admitted;

        internal Rescue.Result IssueContinuation(in H.Input input,Rescue.Result post,Rescue.IFoot foot,
            out RightReturnHandoff.Write write)
        {
            write=default;
            ref var h=ref _w.Continuation;
            if (ContinuationMode==Rescue.Mode.Off || h.State!=ContinuationState.Unseen) return Rescue.Result.None;
            try { h.State=ChooseContinuation(input,post); }
            catch { h.State=ContinuationState.Fault; }
            if (h.State!=ContinuationState.WaitingForSecond) return Rescue.Result.None;

            // The decision is consumed before calling the shared Unity owner, including on a fault.
            var net=h.Original;
            net.y=h.Trial.FootY;
            h.Action=Rescue.Issue(foot,_row.Frame,h.Original,net,ContinuationMode,1);
            h.Selected=h.Action!=Rescue.Result.OwnerUnavailable;
            switch (h.Action)
            {
                case Rescue.Result.Observed: break;
                case Rescue.Result.Applied:
                    write=new RightReturnHandoff.Write(RightReturnHandoff.Owner.Continuation,h.Original,net.y);
                    ref var forecast=ref _w.Forecast;
                    forecast.Command=ForecastCommand.Continuation;
                    forecast.Min=h.Trial.Min; forecast.Projected=h.Trial.Projected;
                    forecast.Gap=h.Trial.Gap; forecast.IssuedY=net.y;
                    _w.LateDuringReadback=true;
                    break;
                case Rescue.Result.OwnerUnavailable:
                    h.State=ContinuationState.OwnerUnavailable;
                    return h.Action;
                case Rescue.Result.WriteFault:
                case Rescue.Result.PublishFault:
                    h.State=h.Action==Rescue.Result.WriteFault ? ContinuationState.WriteFault : ContinuationState.PublishFault;
                    _w.Forecast.Command=ForecastCommand.CommandFault;
                    _w.LateDuringReadback=true;
                    FatalIssue=h.Action;
                    return h.Action;
            }
            _continuationInput=input;
            return h.Action;
        }

        private ContinuationState ChooseContinuation(in H.Input input,Rescue.Result post)
        {
            ref var w=ref _w;
            ref var h=ref w.Continuation;
            if (w.EarlyAction!=Rescue.Result.Applied || w.PhysicalAt!=_row.Frame.Local-1 ||
                !Rescue.Same(_closed.Frame,w.Choice.Frame) || !_row.Frame.Follows(_closed.Frame))
                return ContinuationState.NoAdjacentWrite;
            if (!w.Scope.Matches(w.Entry,w.PriorPrecontact)) return ContinuationState.NoDirectHandoff;
            if (!ZeroFormal(_closed) || _closed.Impulse!=0d) return ContinuationState.PriorSolveUnknown;
            if (_row.Motion!="STEADY") return ContinuationState.Motion;
            if (post!=Rescue.Result.None) return ContinuationState.CompetingCommand;
            // CaptureForecast validated the clock, foot, peer, floor, load and
            // native command data. A genuine native 1/2 is mandatory on this PRE.
            if (w.Forecast.Command!=ForecastCommand.Native || !Near.HasFirst(_row))
                return ContinuationState.MissingInput;
            if (input.FreeSole<=StanceLoadAdmission.MaxGapMeters && input.FreeProjected<=StanceLoadAdmission.MaxGapMeters)
                return Near.InBand(input.FreeSole) && Near.InBand(input.FreeProjected) ?
                    ContinuationState.NativeHeightInBand : ContinuationState.NativeLow;

            // The measured H1 already includes N's physical write. Starting with zero virtual
            // displacement makes both arms compare against the command actually left at H1.
            h.Planned=true;
            h.Original=input.Ankle.Issued;
            h.BaseCap=input.Ankle.Cap;
            h.SelectedCap=input.Ankle.Selected;
            h.Drag=input.Ankle.Drag;
            h.KneeOriginal=input.Knee.Issued; h.KneeCap=input.Knee.Cap; h.KneeSelected=input.Knee.Selected;
            h.FreeAnkle=input.FreeDelta; h.FreeKnee=input.FreeKnee;
            h.Trial=Near.Plan(_row,input,default,false);
            ref readonly var t=ref h.Trial;
            if (t.State!=Near.Status.Shift) return ContinuationState.PlanRejected;
            if (t.End.LowerY!=0f || t.End.LowerV!=0f || t.KneeY!=input.Knee.Issued.y)
                return ContinuationState.RequiresShin;
            if (!(t.End.FootY<0f && t.End.FootY>=-ExpandedMaxDrop)) return ContinuationState.OutsideCap;

            var net=h.Original;
            net.y=t.FootY;
            if (!SameShoeCommand(_row,input,t) || !HipPointPairMobility.V(net) || !(net.y<h.Original.y) ||
                net.magnitude>h.BaseCap+.00001f || net.magnitude>h.SelectedCap+.00001f ||
                !Fits(t.Min,t.Projected,t.Gap) || t.Gap>H.GuardGap)
                return ContinuationState.CommandMismatch;
            return ContinuationState.WaitingForSecond;
        }

        internal bool WantsContinuationEndpoint(in PhysicsStepContext step,int local) =>
            Tracking && _w.Continuation.State==ContinuationState.WaitingForSecond &&
            local==_w.FirstReady+1 && _row.Frame.Local==local && _row.Frame.Step.Matches(step) &&
            _closed.Next==local && Rescue.Same(_closed.Frame,_w.Forecast.First.Frame);

        internal void ReadContinuation(in H.Input now)
        {
            ref var h=ref _w.Continuation;
            h.Second=_row.Frame.Local;
            try { h.State=CompareContinuation(now); }
            catch { h.State=ContinuationState.Fault; }
        }

        private ContinuationState CompareContinuation(in H.Input now)
        {
            ref var h=ref _w.Continuation;
            if (_row.Motion!="STEADY") return ContinuationState.Motion;
            if (_row.Frame.Step.Dt!=_closed.Frame.Step.Dt) return ContinuationState.DifferentDt;
            // In B the measured H2 already includes the real pulse. In A alone the virtual
            // displacement is added to the native endpoint, with a closed zero H1 callback.
            bool applied=h.Action==Rescue.Result.Applied;
            var trial=h.Trial;
            if (applied) trial.End=default;
            h.Read=Near.ReadNext(_closed,_continuationInput,trial,_row,now);
            if (h.Read.State!=Near.Status.VerifiedGeometry && h.Read.State!=Near.Status.GeometryOutside)
                return ContinuationState.ReadCut;
            h.MeasuredKnee=now.KneeGap;
            if (_closed.Nonzero==0)
            {
                h.Compared=true;
                h.NativeResidual=RightReturnHandoff.CompareNative(_row,now,_continuationInput,applied ? h.Trial.End.FootY : 0f);
            }
            if (applied)
                return Near.NewlyAdmitted(_row) && Near.ReadyGeometry(_row) && h.Read.State==Near.Status.VerifiedGeometry ?
                    ContinuationState.ActualPair : ContinuationState.ActualNotAdmitted;
            if (!h.Compared || !float.IsFinite(h.NativeResidual.Max) || h.NativeResidual.Max>RightReturnHandoff.NativeReadbackTolerance)
                return ContinuationState.NativeEndpointMismatch;
            return h.Read.State==Near.Status.VerifiedGeometry ? ContinuationState.ConditionalPair : ContinuationState.GeometryOutside;
        }

        private void FinishContinuation()
        {
            ref var h=ref _w.Continuation;
            if (h.State==ContinuationState.Unseen)
                h.State=_w.FirstReady==0 ? ContinuationState.NoFirst : ContinuationState.FirstNotVisited;
            else if (h.State==ContinuationState.WaitingForSecond)
            {
                if (_w.Forecast.Second.Frame.Local>0) h.State=ContinuationState.EndpointMissing;
                else if (ReleaseAfter(_w.Forecast.First,_w)) h.State=ContinuationState.Released;
                else h.State=_w.End switch {
                    "CLOCK_OR_IDENTITY_BREAK" or "RESTART" => ContinuationState.Discontinuity,
                    "OPEN_AT_STOP" => ContinuationState.Censored, "READ_FAULT" => ContinuationState.Fault,
                    _ => ContinuationState.EndpointMissing };
            }
            int outcome=_w.Joined>0 ? 1 : _w.UnknownSolves>0 ? 2 : 0;
            _continuationCounts[(int)h.State,outcome]++;
            switch (h.Action)
            {
                case Rescue.Result.Observed: _continuationObserved++; break;
                case Rescue.Result.Applied: _continuationApplied++; break;
                case Rescue.Result.OwnerUnavailable: _continuationOwnerMiss++; break;
                case Rescue.Result.WriteFault: _continuationWriteFaults++; break;
                case Rescue.Result.PublishFault: _continuationPublishFaults++; break;
            }
            if (h.Selected)
            {
                _continuationSelected++;
                if (_w.Joined>0) _continuationSelectedJoined++;
                if (Near.NewlyAdmitted(_w.Forecast.Second) && Near.ReadyGeometry(_w.Forecast.Second)) _continuationH2Admitted++;
                if (JoinedSecond(_w.Forecast.Second)) _continuationH2Joined++;
            }
            _continuationInput=default;
        }

        private static void VectorMm(StringBuilder b,Vector3 v) =>
            b.Append(Mm(v.x)).Append('|').Append(Mm(v.y)).Append('|').Append(Mm(v.z));

        private void AppendContinuation(StringBuilder b,in Window w)
        {
            ref readonly var h=ref w.Continuation;
            ref readonly var f=ref w.Forecast;
            b.Append("\nRIGHT_SHOE_H2_CONTINUATION_WINDOW_V042320/entry-priorWrite-first-readSecond=")
                .Append(w.Entry.Local).Append('|').Append(w.EarlyAction==Rescue.Result.Applied ? w.PhysicalAt : 0)
                .Append('|').Append(w.FirstReady).Append('|').Append(h.Second)
                .Append("/epoch-root-foot-floor=").Append(w.Entry.Step.Epoch).Append('|').Append(w.Entry.Root)
                .Append('|').Append(w.Entry.Body).Append('|').Append(w.Entry.Floor)
                .Append("/state=").Append(h.State).Append("/selected=").Append(h.Selected)
                .Append("/mode-action=").Append(ContinuationMode).Append('|').Append(h.Action)
                .Append("/baselineH2-min-projected-gapMm=");
            if (f.Available || h.Planned) TripleMm(b,f.UnchangedMin,f.UnchangedProjected,f.UnchangedGap); else b.Append("NA");
            if (h.Planned)
            {
                b.Append("/plan=").Append(h.Trial.State).Append("/originalXYZ-base-selected=")
                    .Append(N(h.Original.x)).Append('|').Append(N(h.Original.y)).Append('|').Append(N(h.Original.z))
                    .Append('|').Append(N(h.BaseCap)).Append('|').Append(N(h.SelectedCap))
                    .Append("/first-shared-source-dtMs-drag=").Append(f.First.Frame.Step.Sequence).Append('|')
                    .Append(f.First.Frame.Source.Sequence).Append('|').Append(N(f.First.Frame.Step.Dt*1000f)).Append('|').Append(N(h.Drag))
                    .Append("/kneeXYZ-base-selected=").Append(N(h.KneeOriginal.x)).Append('|').Append(N(h.KneeOriginal.y))
                    .Append('|').Append(N(h.KneeOriginal.z)).Append('|').Append(N(h.KneeCap)).Append('|').Append(N(h.KneeSelected))
                    .Append("/freeAnkleXYZmm=");
                VectorMm(b,h.FreeAnkle);
                b.Append("/freeKneeXYZmm="); VectorMm(b,h.FreeKnee);
                if (h.Trial.Issued)
                {
                    b.Append("/candidateAy-offsetMm=").Append(N(h.Trial.FootY)).Append('|').Append(Mm(h.Trial.End.FootY))
                        .Append("/candidateH2-min-projected-gapMm=");
                    TripleMm(b,h.Trial.Min,h.Trial.Projected,h.Trial.Gap);
                }
            }
            if (h.Second>0 && h.State is ContinuationState.ReadCut or ContinuationState.NativeEndpointMismatch or
                ContinuationState.GeometryOutside or ContinuationState.ConditionalPair or ContinuationState.ActualPair or ContinuationState.ActualNotAdmitted)
                b.Append("/endpoint=").Append(h.Read.State);
            if (h.Compared)
            {
                b.Append("/issuedForecastMaxResidualMm=").Append(Mm(h.NativeResidual.Max))
                    .Append("/issuedForecastResidual-min-projected-gapY-gapXZ-kneeMm=").Append(Mm(h.NativeResidual.Sole))
                    .Append('|').Append(Mm(h.NativeResidual.Projected)).Append('|').Append(Mm(h.NativeResidual.AnkleY))
                    .Append('|').Append(Mm(h.NativeResidual.AnkleXZ)).Append('|').Append(Mm(h.NativeResidual.Knee))
                    .Append("/measuredH2-gapY-gapXZmm=").Append(Mm(f.Second.GapY)).Append('|').Append(Mm(f.Second.GapXZ))
                    .Append("/measuredKneeXYZmm=");
                VectorMm(b,h.MeasuredKnee);
            }
            if (h.Second>0 && h.Read.State is Near.Status.VerifiedGeometry or Near.Status.GeometryOutside)
            {
                b.Append("/readH2-min-projected-gapMm=");
                TripleMm(b,h.Read.Min,h.Read.Projected,h.Read.Gap);
            }
            b.Append("/actualH2-min-projected-gapMm=");
            if (f.Second.Frame.Local>0 && f.Second.Geometry=="GATE" && !f.Second.GeometryReadFault)
                TripleMm(b,f.Second.Min,f.Second.Pred,f.Second.Frame.Gap);
            else b.Append("NA");
            b.Append("/actualH2-local-ready=").Append(f.Second.Frame.Local).Append('|')
                .Append(f.Second.Frame.Local>0 && f.Second.Gate!=null ? f.Second.Ready.ToString() : "NA")
                .Append("/actualH2-loadMask-closedAt-nonzeroHits-netNs=")
                .Append(f.Second.LoadsKnown ? ((int)f.Second.Loads).ToString() : "NA").Append('|').Append(f.Second.Next).Append('|')
                .Append(Readable(f.Second) ? f.Second.Nonzero.ToString() : "NA").Append('|').Append(Readable(f.Second) ? N(f.Second.Impulse) : "NA")
                .Append("/actualH2JoinedSignedNs=").Append(JoinedSecond(f.Second) ? N(f.Second.Impulse) : "NA")
                .Append("/actualWindow-firstJoined-count-signedNs-unknown=").Append(w.FirstJoined).Append('|')
                .Append(w.Joined).Append('|').Append(w.Joined>0 ? N(w.Signed) : "NA").Append('|').Append(w.UnknownSolves)
                .Append("/end-local=").Append(w.End).Append('|').Append(w.EndLocal)
                .Append("/loadSource=CLOSED_FORMAL_SOLVE");
        }

        private void AppendContinuationTotals(StringBuilder b)
        {
            b.Append("\nRIGHT_SHOE_H2_CONTINUATION_SUMMARY_V042320/scope=OrdinarySteady")
                .Append("/entries-saved-omitted=").Append(_entries).Append('|').Append(_kept).Append('|').Append(_omitted)
                .Append("/selected-actualWindowJoined-actualH2Joined=").Append(_continuationSelected)
                .Append('|').Append(_continuationSelectedJoined).Append('|').Append(_continuationH2Joined)
                .Append("/mode=").Append(ContinuationMode)
                .Append("/observed-applied-ownerMiss-writeFault-publishFault=").Append(_continuationObserved).Append('|')
                .Append(_continuationApplied).Append('|').Append(_continuationOwnerMiss).Append('|')
                .Append(_continuationWriteFaults).Append('|').Append(_continuationPublishFaults)
                .Append("/selectedActualH2Admitted=").Append(_continuationH2Admitted)
                .Append("/stateCounts-closedWithoutJoin-actualJoined-incomplete=");
            for (int state=0;state<_continuationCounts.GetLength(0);state++)
            {
                int closed=_continuationCounts[state,0], joined=_continuationCounts[state,1], incomplete=_continuationCounts[state,2];
                if (closed+joined+incomplete>0)
                    b.Append((ContinuationState)state).Append('=').Append(closed).Append('|').Append(joined).Append('|').Append(incomplete).Append(',');
            }
            b.Append("/loadSource=CLOSED_FORMAL_SOLVE");
        }
    }
}
