using System;
using System.Collections.Generic;
using System.Text;
using Tick = MakemitAGA.ActiveRagdollLab.Physics.BilateralFootTransitionTrace.Tick;
using Frame = MakemitAGA.ActiveRagdollLab.Physics.RightReleaseIssuedSequence.Receipt;
using Height = MakemitAGA.ActiveRagdollLab.Physics.RightReleaseVerticalTrace;

namespace MakemitAGA.ActiveRagdollLab.Physics
{
    // Settle FOR_N at PRE_N+1. A precontact exit is its own free segment, even if its
    // next real formal entry belongs to the same native load control as an earlier exit.
    internal sealed class RightFreeHeightHistory
    {
        [Flags]
        private enum Event { None=0, CrossedDepth=1, ComBelowDepth=2, StrongWhileDeep=4, Miss=8, Formal=16, AlreadyDeep=32, ComAlreadyBelow=64 }
        private struct Descent
        {
            internal int From;
            internal double Change;
            internal void Read(int local,float delta)
            {
                if (!(delta<0)) { this=default;return; }
                if (From==0) From=local;
                Change+=delta;
            }
        }
        private struct Solve
        {
            internal Height.Row Row;
            internal float MeasuredCeiling,StartCeiling,IssuedMin;
            internal bool Steady,Strong,EdgeKnown,StrongEdge;
            internal RightLandingChainHeight Chain;
            internal bool ClosureKnown => Row.Paired && Row.Predicted;
        }
        private struct Landmark
        {
            internal int Local,OpenDepth,Issue;
            internal Event Kind;
            internal string Motion;
            internal float Bottom,Ceiling,IssuedMin,IssuedCeiling;
            internal Descent Com,ShinAnkle;
            internal bool Strong,Free;
            internal RightLandingChainHeight Chain;
        }
        private const int Before=32,After=3,MaxRows=192,MaxEvents=32;
        private readonly Solve[] _recent=new Solve[Before];
        private readonly List<Solve> _rows=new();
        private readonly List<Landmark> _events=new();
        private int _issues,_paired,_unpaired,_noCommand,_noTether,_closureFailures,_eventCount,_rowOmitted;
        private int _preCount,_measured,_soleClosed,_chainClosed,_mismatches;
        private int _recentCount,_next,_through,_lastRequested;
        private Descent _com,_shinAnkle;
        private Solve _pending;
        private Landmark _extraFormal;

        private void Keep(in Solve s)
        {
            if (s.Row.At.Local<=_lastRequested) return;
            _lastRequested=s.Row.At.Local;
            if (_rows.Count<MaxRows) _rows.Add(s); else _rowOmitted++;
        }
        private void Push(in Solve s)
        {
            _recent[_next]=s;_next=(_next+1)%Before;_recentCount=Math.Min(Before,_recentCount+1);
            if (s.Row.At.Local<=_through) Keep(s);
        }
        private void Mark(in Tick t,Event kind,float ceiling,in Solve previous,bool adjacent,bool free,bool strong)
        {
            _eventCount++;
            if (_events.Count>=MaxEvents) return;
            bool forecast=adjacent && previous.Row.Predicted && previous.Row.Inside && previous.Row.IssuedInside;
            _events.Add(new Landmark { Local=t.Local,OpenDepth=t.RightOpenDepth,Kind=kind,Motion=t.Motion,
                Free=free,Strong=strong,Chain=t.ChainHeight,
                Bottom=t.BoxMin,Ceiling=ceiling,Com=_com,ShinAnkle=_shinAnkle,Issue=forecast?previous.Row.At.Local:0,
                IssuedMin=forecast?previous.IssuedMin:float.NaN,IssuedCeiling=forecast?previous.Row.Ceiling:float.NaN });
            for (int i=0;i<_recentCount;i++) Keep(_recent[(_next-_recentCount+i+Before)%Before]);
            _through=t.Local+After-1;
        }
        // Source posture can change on an adjacent PRE even if a COM velocity receipt
        // is absent. Use the stamped shin body for this edge only.
        private static bool ChainFollows(Height.Point endpoint,in RightLandingChainHeight chain,in Solve previous)
        {
            var start=previous.Row.At;
            start.Lower=previous.Chain.Lower;
            endpoint.Lower=chain.Lower;
            return endpoint.Follows(start);
        }
        internal void Read(in Tick t,Frame f,bool free)
        {
            var current=Height.Point.FromFreeReceipt(t,f);
            var chain=t.ChainHeight;
            _preCount++;
            if (chain.HasActual) _measured++;
            if (chain.Sole==RightLandingChainHeight.SoleState.Closed) _soleClosed++;
            if (chain.Chain==RightLandingChainHeight.ChainState.Closed) _chainClosed++;
            if (chain.Sole==RightLandingChainHeight.SoleState.Mismatch || chain.Chain==RightLandingChainHeight.ChainState.Mismatch) _mismatches++;
            bool steady=t.Motion=="STEADY",strong=RightReleaseIssuedSequence.Strong(t);
            bool deep=t.Inside && OrdinaryFootEntry.TooDeep(t.BoxMin);
            float ceiling=t.Inside?Height.MeasuredCeiling(f):float.NaN;
            bool comBelow=OrdinaryFootEntry.TooDeep(ceiling);
            var previous=_pending;
            bool hasPrevious=previous.Row.At.Local!=0;
            bool adjacent=hasPrevious && current.Follows(_pending.Row.At);
            var kind=Event.None;
            if (steady || (hasPrevious && _pending.Steady))
            {
                if (deep && adjacent && _pending.Row.Inside && !OrdinaryFootEntry.TooDeep(_pending.Row.At.Box)) kind|=Event.CrossedDepth;
                else if (deep && (!adjacent || !_pending.Row.Inside || (!_pending.Steady && steady))) kind|=Event.AlreadyDeep;
                if (comBelow)
                {
                    if (adjacent && float.IsFinite(previous.StartCeiling) && !OrdinaryFootEntry.TooDeep(previous.StartCeiling)) kind|=Event.ComBelowDepth;
                    else if (!adjacent || !float.IsFinite(previous.StartCeiling) || (!previous.Steady && steady)) kind|=Event.ComAlreadyBelow;
                }
                if (deep && strong && (!adjacent || !_pending.Strong)) kind|=Event.StrongWhileDeep;
                if (t.Miss) kind|=Event.Miss;
                if (t.Active && (t.Ordinary || t.Recovery)) kind|=Event.Formal;
            }
            if (hasPrevious)
            {
                var s=_pending;s.Row.PairTo(current);
                if (s.Row.Paired)
                {
                    _paired++;s.MeasuredCeiling=ceiling;
                    _com.Read(s.Row.At.Local,s.Row.ActualCom);_shinAnkle.Read(s.Row.At.Local,s.Row.LowerAnchor);
                    if (s.ClosureKnown && MathF.Abs(s.Row.ActualCom-s.Row.Expected)>LandingFootTraction.LandingMargin) _closureFailures++;
                }
                else { _unpaired++;_com=_shinAnkle=default; }
                Push(s);_pending=default;
            }
            bool keepFormal=!free && t.Active && (t.Ordinary || t.Recovery);
            if (keepFormal && ((kind & Event.Formal)==0 || _events.Count>=MaxEvents))
                _extraFormal=new Landmark { Local=t.Local, Kind=Event.Formal, Motion=t.Motion, Strong=strong, Chain=chain };
            if (kind!=Event.None) Mark(t,kind,ceiling,previous,adjacent,free,strong);
            if (!free) return;
            var row=Height.Row.ForFree(current,t,f);
            if (!row.Predicted) _noCommand++;
            // A mismatched Y command cannot explain the measured displacement.
            if (row.At.Sample.Command.Known && f?.Predicted==true &&
                !(MathF.Abs(row.At.Sample.Command.Net-f.Motion.AppliedLinearA.y)<=.0001f)) row.At.Sample.Command=default;
            if (!row.At.Sample.Command.Known) _noTether++;
            _issues++;
            bool edgeKnown=adjacent || (strong && ChainFollows(current,chain,previous));
            _pending=new Solve { Row=row,MeasuredCeiling=float.NaN,StartCeiling=ceiling,IssuedMin=f?.Predicted==true?f.Issued.Box:float.NaN,Steady=steady,Strong=strong,
                EdgeKnown=edgeKnown,StrongEdge=strong && edgeKnown && !previous.Strong,Chain=chain };
        }
        internal void Finish()
        {
            if (_pending.Row.At.Local==0) return;
            _unpaired++;Push(_pending);_pending=default;
        }
        internal void Append(StringBuilder b,int origin,int control)
        {
            b.Append("\nRIGHT_FREE_HEIGHT_WINDOW_V042260/origin-nativeControl=").Append(origin).Append('|').Append(control)
                .Append("/issues-paired-unpaired-open=").Append(_issues).Append('|').Append(_paired).Append('|').Append(_unpaired).Append('|').Append(_pending.Row.At.Local!=0?1:0)
                .Append("/missingPrediction-missingTether-comClosureOverMargin=").Append(_noCommand).Append('|').Append(_noTether).Append('|').Append(_closureFailures)
                .Append("/events-omitted-rows-omitted=").Append(_eventCount).Append('|').Append(_eventCount-_events.Count).Append('|').Append(_rows.Count).Append('|').Append(_rowOmitted);
            b.Append("\nRIGHT_CHAIN_HEIGHT_WINDOW_V042270/origin-nativeControl=").Append(origin).Append('|').Append(control)
                .Append("/pre-measured-soleClosed-chainClosed-mismatch=").Append(_preCount).Append('|').Append(_measured)
                .Append('|').Append(_soleClosed).Append('|').Append(_chainClosed).Append('|').Append(_mismatches)
                .Append("/events-omitted-rows-omitted=").Append(_eventCount).Append('|').Append(_eventCount-_events.Count)
                .Append('|').Append(_rows.Count).Append('|').Append(_rowOmitted)
                .Append("/separateFormalPRE=").Append(_extraFormal.Local);
            int rowIndex=0;
            foreach (var e in _events)
            {
                // A free landmark normally has a detailed STEP. Preserve the decisive PRE at
                // contact takeover or on row overflow without inventing an extra free command.
                while (rowIndex<_rows.Count && _rows[rowIndex].Row.At.Local<e.Local) rowIndex++;
                bool inSteps=rowIndex<_rows.Count && _rows[rowIndex].Row.At.Local==e.Local;
                AppendChainEvent(b,origin,e,inSteps);
                b.Append("\nRIGHT_FREE_HEIGHT_EVENT_V042260/origin-endpoint-event=").Append(origin).Append('|').Append(e.Local).Append('|').Append(e.Kind)
                    .Append("/motion=").Append(e.Motion??"NA").Append("/nativeOpenDepth=").Append(e.OpenDepth)
                    .Append("/min-fixedMeasuredComCeilingMm=").Append(Mm(e.Bottom)).Append('|').Append(Mm(e.Ceiling))
                    .Append("/previousIssue-predictedMin-fixedIssuedComCeilingMm=").Append(e.Issue).Append('|').Append(Mm(e.IssuedMin)).Append('|').Append(Mm(e.IssuedCeiling))
                    .Append("/consecutiveComDownFrom-dyMm=").Append(e.Com.From).Append('|').Append(e.Com.From==0?"NA":Mm(e.Com.Change))
                    .Append("/consecutiveShinAnkleDownFrom-dyMm=").Append(e.ShinAnkle.From).Append('|').Append(e.ShinAnkle.From==0?"NA":Mm(e.ShinAnkle.Change));
            }
            if (_extraFormal.Local>0) AppendChainEvent(b,origin,_extraFormal,false);
            foreach (var s in _rows)
            {
                b.Append("\nRIGHT_CHAIN_HEIGHT_STEP_V042270/origin-local=").Append(origin).Append('|').Append(s.Row.At.Local)
                    .Append("/steady-strong-strongEdge=").Append(s.Steady).Append('|').Append(s.Strong).Append('|').Append(s.Strong && !s.EdgeKnown?"Unknown":s.StrongEdge.ToString());
                s.Chain.Append(b);
                Height.AppendRow(b,origin,s.Row,freeHistory:true);
                b.Append("/issueSteady=").Append(s.Steady).Append("/endpointMeasuredCeilingMm=").Append(Mm(s.MeasuredCeiling))
                    .Append("/comClosure=").Append(!s.ClosureKnown?"Unknown":MathF.Abs(s.Row.ActualCom-s.Row.Expected)<=LandingFootTraction.LandingMargin?"WithinMargin":"Mismatch");
            }
        }
        private static void AppendChainEvent(StringBuilder b,int origin,in Landmark e,bool inSteps)
        {
            b.Append("\nRIGHT_CHAIN_HEIGHT_EVENT_V042270/origin-local-event=").Append(origin).Append('|').Append(e.Local)
                .Append('|').Append(e.Kind).Append("/free-strong=").Append(e.Free).Append('|').Append(e.Strong)
                .Append("/motion=").Append(e.Motion??"NA").Append("/detail=").Append(inSteps?"Step":"Here");
            if (!inSteps) e.Chain.Append(b);
        }
        private static string Mm(double value)=>RightFormalLoadAudit.Number(1000d*value);
    }
}
