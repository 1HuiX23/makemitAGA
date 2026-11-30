using System;
using System.Collections.Generic;
using System.Text;
using MakemitAGA.ActiveRagdollLab.Runtime;
using UnityEngine;
using Trace = MakemitAGA.ActiveRagdollLab.Physics.BilateralFootTransitionTrace;
using Tick = MakemitAGA.ActiveRagdollLab.Physics.BilateralFootTransitionTrace.Tick;
using Point = MakemitAGA.ActiveRagdollLab.Physics.RightLandingCoordination.Point;
using Shoe = MakemitAGA.ActiveRagdollLab.Physics.RightReleaseIssuedSequence.Receipt;
using Shin = MakemitAGA.ActiveRagdollLab.Physics.RightShinLandingBudget.Receipt;

namespace MakemitAGA.ActiveRagdollLab.Physics
{
    // First issued downward crossing per free spell. Keep the short force history apart
    // from the longer native contact history. Only the real formal ledger supplies impulse.
    internal sealed class RightFreeCrossingAudit
    {
        internal const int DetailSteps=8, Limit=Trace.MaxPerSideKind;
        private const double Horizon=2d;
        internal static bool Moving(string motion) => motion is "START" or "ACCEL" or "STEADY" or "TURN" or "DECEL" or "STOP" or "LOW_SPEED" or "TRANSITION";
        private readonly List<Window> _windows=new();
        private Window _open;
        private bool _seenInSpell, _fromBoundary, _fiveLast;
        private int _priorMiss, _missing, _seen, _moving, _missingTotal, _outside;
        private double _fiveSeconds;
        private int _late=-1;
        internal bool Tracking => _open!=null;
        internal bool WantsDetail => _open!=null && _open.Count<DetailSteps && _open.Preview==0;
        internal bool HasShinRequest => _late>=0;

        private struct Mark
        {
            internal Point P;
            internal string Motion;
            internal double FiveSeconds, HoldSeconds;
            internal bool MissPending, RenderFresh;
            internal int Held;
            internal Mark(in Tick t,double five)
            {
                P=new Point(t); Motion=t.Motion; FiveSeconds=five;
                HoldSeconds=t.RightHoldKnown ? t.RightEntryHoldSeconds : double.NaN;
                MissPending=t.PendingMiss || t.Miss; RenderFresh=t.Fresh; Held=t.Held;
            }
        }

        private struct Command
        {
            internal Mark At;
            internal bool Issued, Prepared, Attached;
            internal float Com, PredCom, PredBottom, ActualCom, ActualBottom;
            internal int Endpoint;
            internal string EndpointOwner;
            internal RightAnkleLandingSequence.Tether Ankle;
            internal Vector3 Net, DriveTorque;
            internal Shin Shin;
        }

        private sealed class Window
        {
            internal readonly Command[] Rows=new Command[DetailSteps];
            internal int Count, PriorMiss, MissingBefore, Preview, PreviewClosed, Last, PreviewCount, ActivePreview, LastPreview, LastClosed;
            internal string End, CloseReason, LastCloseReason;
            internal bool FromBoundary;
            internal double Elapsed;
            internal Mark Seed, FirstMiss, FirstStrong, FirstPreview, Formal;
            internal RightFormalLoadAudit.Start Kind;
        }

        private static bool GetShoe(in Tick t,out Shoe shoe)
        {
            shoe=t.IssuedShoe;
            return shoe?.Matches(t)==true && shoe.Lower==t.Coordination.Lower && (shoe.Predicted || shoe.Geometry) && HipPointPairMobility.V(shoe.Pose.Com);
        }
        private static bool Five(in Tick t) => t.Full && t.QualifiedIdentity && t.RightIdentity.Qualified && t.RightIdentity.Collider==t.Floor;

        private void NewSpell(bool boundary)
        {
            _seenInSpell=false; _fromBoundary=boundary; _priorMiss=0; _missing=0;
        }
        private void Close(string reason)
        {
            if (_open!=null) _open.End=reason;
            _open=null; _late=-1;
        }
        internal void Cut(string reason)
        {
            Close(reason); NewSpell(false); _fiveLast=false; _fiveSeconds=0d;
        }
        internal void Observe(in Tick previous,in Tick t)
        {
            _late=-1;
            bool adjacent=previous.Local>0 && Trace.Next(previous,t);
            if (!adjacent) Cut("Discontinuity");
            if (_open!=null && !new Point(t).SameShape(_open.Seed.P)) Cut("ShapeChanged");
            bool samePlane=adjacent && (previous.RightFloorCenter-t.RightFloorCenter).sqrMagnitude<=1e-12f &&
                (previous.RightFloorHalf-t.RightFloorHalf).sqrMagnitude<=1e-12f;
            bool five=Five(t);
            _fiveSeconds=five && _fiveLast && samePlane ? _fiveSeconds+previous.Step.Dt : 0d;
            _fiveLast=five;
            double fiveTime=five ? _fiveSeconds : double.NaN;
            bool free=!t.Active && !t.Precontact;
            bool wasOwned=previous.Active || previous.Precontact;
            bool endedPreview=adjacent && previous.Precontact && !t.Precontact;
            bool pose=GetShoe(t,out var shoe);
            bool issued=free && pose && t.DescentShoe.Free && shoe.Predicted &&
                float.IsFinite(t.BoxMin) && float.IsFinite(shoe.Issued.Box);
            if (_open!=null)
            {
                var w=_open;
                w.Elapsed+=previous.Step.Dt; w.Last=t.Local;
                if (w.Elapsed>Horizon+1e-6) Close("Horizon");
                else
                {
                    CloseEndpoint(w,t,pose ? shoe.Pose.Com.y : t.Vertical.Known ? t.Vertical.ComY : float.NaN);
                    if (t.Precontact)
                    {
                        if (w.ActivePreview==0 && t.RightPrecontactOrigin==t.Local)
                        {
                            w.ActivePreview=w.LastPreview=t.Local; w.PreviewCount++;
                            if (w.Preview==0) { w.Preview=t.Local; w.FirstPreview=new Mark(t,fiveTime); }
                        }
                        else if (w.ActivePreview==0 || t.RightPrecontactOrigin!=w.ActivePreview) Close("UnmatchedPreview");
                    }
                    if (endedPreview)
                    {
                        if (t.RightCloseOrigin!=w.ActivePreview || w.ActivePreview==0 || t.RightCloseReason==RightFootPrecontact.End.None ||
                            (t.Active && t.RightCloseReason!=RightFootPrecontact.End.Handoff)) Close("UnmatchedPreview");
                        else
                        {
                            w.LastClosed=t.Local; w.LastCloseReason=t.RightCloseReason.ToString(); w.ActivePreview=0;
                            if (w.PreviewClosed==0) { w.PreviewClosed=t.Local; w.CloseReason=w.LastCloseReason; }
                        }
                    }
                    if (_open!=null && t.Miss && !t.Active && w.FirstMiss.P.Local==0) w.FirstMiss=new Mark(t,fiveTime);
                    if (_open!=null && t.Active)
                    {
                        if (t.Ordinary!=t.Recovery && t.EventFloor==t.Floor)
                        { w.Formal=new Mark(t,fiveTime); w.Kind=t.Ordinary ? RightFormalLoadAudit.Start.Ordinary : RightFormalLoadAudit.Start.Recovery; }
                        Close(w.Formal.P.Local==0 ? "UnmatchedFormal" : w.Kind.ToString());
                    }
                    // A proved timeout can be followed by a second, independently identified
                    // preview. Keep its later outcome, including its gait phase, separate.
                    else if (endedPreview && _open!=null && t.RightCloseReason!=RightFootPrecontact.End.Timeout) Close("PreviewClosed");
                }
            }
            if (free && wasOwned && adjacent) NewSpell(true);
            if (free && Moving(t.Motion))
            {
                _moving++;
                if (!issued) { _missing++; _missingTotal++; }
                bool crossing=!_seenInSpell && issued && t.Inside && !OrdinaryFootEntry.TooDeep(t.BoxMin) && OrdinaryFootEntry.TooDeep(shoe.Issued.Box);
                if (crossing && !FootBoxGeometry.Inside(shoe.Issued.Foot,shoe.Issued.R,t.RightPose.Center,t.RightPose.Half,
                    t.RightFloorCenter,t.RightFloorHalf)) { _outside++; crossing=false; }
                if (crossing)
                {
                    Close("NextFreeCrossing");
                    _seenInSpell=true; _seen++;
                    if (_windows.Count<Limit)
                    {
                        _open=new Window { Seed=new Mark(t,fiveTime), PriorMiss=_priorMiss, MissingBefore=_missing,
                            FromBoundary=_fromBoundary, Last=t.Local };
                        _windows.Add(_open);
                    }
                }
            }
            if (free && t.Miss && _priorMiss==0) _priorMiss=t.Local;
            if (_open==null || !free) return;
            var current=new Mark(t,fiveTime);
            if (t.Miss && _open.FirstMiss.P.Local==0) _open.FirstMiss=current;
            if (current.P.Strong && _open.FirstStrong.P.Local==0) _open.FirstStrong=current;
            if (_open.Preview!=0 || _open.Count==DetailSteps) return;
            int i=_open.Count++;
            _open.Rows[i]=new Command { At=current, Issued=issued, Com=pose ? shoe.Pose.Com.y : float.NaN,
                PredCom=issued ? shoe.Issued.Com.y : float.NaN, PredBottom=issued ? shoe.Issued.Box : float.NaN,
                ActualCom=float.NaN, ActualBottom=float.NaN, Ankle=issued ? shoe.Motion.Tether : default,
                Net=issued ? shoe.Motion.AppliedLinearA : default, DriveTorque=issued ? shoe.Motion.Angular.Drive : default, Prepared=issued && shoe.ApproachPrepared };
            if (issued) _late=i;
        }

        private static void CloseEndpoint(Window w,in Tick t,float com)
        {
            if (w.Count==0) return;
            ref var r=ref w.Rows[w.Count-1];
            if (t.Local!=r.At.P.Local+1) return;
            r.Endpoint=t.Local; r.EndpointOwner=t.Active ? "Formal" : t.Precontact ? "Precontact" : "Free";
            r.ActualBottom=t.BoxMin; r.ActualCom=com;
        }
        internal bool WantsShin(in PhysicsStepContext step,int local) =>
            _late>=0 && _open.Rows[_late].At.P.Local==local && _open.Rows[_late].At.P.Step.Matches(step);

        internal bool AttachShin(in Tick t,in Shin receipt)
        {
            if (!WantsShin(t.Step,t.Local)) return false;
            ref var row=ref _open.Rows[_late]; ref readonly var p=ref row.At.P;
            if (!p.Source.Matches(t.Source.Clock) || p.Root!=t.Source.Root || p.Body!=t.Body || p.Floor!=t.Floor ||
                p.Input.Lower!=t.Coordination.Lower || p.Input.Upper!=t.Coordination.Upper || p.Input.Parent!=t.Coordination.Parent) return false;
            row.Shin=receipt; row.Attached=true; _late=-1;
            return true;
        }

        private static string N(double value) => RightFormalLoadAudit.Number(value);
        private static string Mm(double value) => N(1000d*value);
        private static StringBuilder V(StringBuilder b,Vector3 v) => b.Append(N(v.x)).Append(',').Append(N(v.y)).Append(',').Append(N(v.z));
        private static void MarkRow(StringBuilder b,int seed,string kind,in Mark m)
        {
            var p=m.P;
            if (p.Local==0) return;
            b.Append("\nRIGHT_FREE_CROSSING_MARK_V042400/seed-kind-local=").Append(seed).Append('|').Append(kind).Append('|').Append(p.Local)
                .Append("/epoch-shared-source=").Append(p.Step.Epoch).Append('|').Append(p.Step.Sequence).Append('|').Append(p.Source.Sequence)
                .Append("/root-foot-lower-floor=").Append(p.Root).Append('|').Append(p.Body).Append('|').Append(p.Input.Lower).Append('|').Append(p.Floor)
                .Append("/motion-phase-strong-owner=").Append(m.Motion).Append('|').Append(p.Phase).Append('|').Append(p.Strong).Append('|').Append(p.Owner)
                .Append("/solveDtMs-fresh-held=").Append(Mm(p.Step.Dt)).Append('|').Append(m.RenderFresh).Append('|').Append(m.Held)
                .Append("/sourceAgeMs-renderDtMs=").Append(Mm(p.Age)).Append('|').Append(Mm(p.Source.Dt))
                .Append("/actualMin-ankleGapMm=").Append(Mm(p.Box.Box)).Append('|').Append(Mm((p.Box.FootAnkle-p.Box.LowerAnkle).magnitude))
                .Append("/entry-held-five-qualified=").Append(p.HasEntry).Append('|').Append(p.HeldIdentity).Append('|').Append(p.Five).Append('|').Append(p.Qualified)
                .Append("/observedFiveMs-nativeEntryHoldMs=").Append(Mm(m.FiveSeconds)).Append('|').Append(Mm(m.HoldSeconds))
                .Append("/openDepth-pendingMiss=").Append(p.Latch).Append('|').Append(m.MissPending);
            p.Identity.Append(b,p.Floor);
        }
        internal void Append(StringBuilder b,RightFormalLoadAudit ledger)
        {
            b.Append("\nRIGHT_FREE_CROSSING_SUMMARY_V042400/seen-saved-omitted=").Append(_seen).Append('|').Append(_windows.Count).Append('|').Append(_seen-_windows.Count)
                .Append("/freeMoving-missingIssued=").Append(_moving).Append('|').Append(_missingTotal).Append("/outsidePredictedFootprint=").Append(_outside).Append("/authority=READ_ONLY");
            foreach (var w in _windows)
            {
                int seed=w.Seed.P.Local;
                b.Append("\nRIGHT_FREE_CROSSING_WINDOW_V042400/seed=").Append(seed).Append("/knownFreeBoundary-missingMovingIssuedBefore=").Append(w.FromBoundary).Append('|').Append(w.MissingBefore)
                    .Append("/missBeforeSeed-firstMiss-firstStrong=").Append(w.PriorMiss).Append('|').Append(w.FirstMiss.P.Local).Append('|').Append(w.FirstStrong.P.Local)
                    .Append("/preview-close-reason=").Append(w.Preview).Append('|').Append(w.PreviewClosed).Append('|').Append(w.CloseReason??"None")
                    .Append("/previewCount-lastOrigin-lastClose-reason=").Append(w.PreviewCount).Append('|').Append(w.LastPreview).Append('|')
                    .Append(w.LastClosed).Append('|').Append(w.LastCloseReason??"None")
                    .Append("/formal-last-end=").Append(w.Formal.P.Local).Append('|').Append(w.Last).Append('|').Append(w.End??"Open")
                    .Append("/actualOutcome-joined-Ns=");
                var f=w.Formal.P;
                if (f.Local==0) b.Append("NoJoinedFormal|NA|NA");
                else if (ledger?.AppendIntervalLoad(b,f.Step,f.Source,f.Local,f.Root,f.Body,f.Floor,w.Kind)==null) b.Append("Unknown|NA|NA");
                MarkRow(b,seed,"Strong",w.FirstStrong); MarkRow(b,seed,"FirstMiss",w.FirstMiss);
                MarkRow(b,seed,"Precontact",w.FirstPreview); MarkRow(b,seed,"Formal",w.Formal);
                for (int i=0;i<w.Count;i++) AppendCommand(b,seed,w.Rows[i]);
            }
        }
        private static void AppendCommand(StringBuilder b,int seed,in Command r)
        {
            var p=r.At.P;
            MarkRow(b,seed,"Free",r.At);
            b.Append("\nRIGHT_FREE_CROSSING_STEP_V042400/seed-local-next=").Append(seed).Append('|').Append(p.Local).Append('|').Append(r.Endpoint)
                .Append("/nextOwner=").Append(r.EndpointOwner??"Unknown")
                .Append("/current-predicted-nextMinMm=").Append(Mm(p.Box.Box)).Append('|').Append(Mm(r.PredBottom)).Append('|').Append(Mm(r.ActualBottom))
                .Append("/predCom-rotationMm=").Append(Mm(r.PredCom-r.Com)).Append('|').Append(Mm((r.PredBottom-p.Box.Box)-(r.PredCom-r.Com)))
                .Append("/measuredCom-rotationMm=").Append(Mm(r.ActualCom-r.Com)).Append('|').Append(Mm((r.ActualBottom-p.Box.Box)-(r.ActualCom-r.Com)))
                .Append("/prepared-issued=").Append(r.Prepared).Append('|').Append(r.Issued)
                .Append("/ankleNet-baseCap-selectedCap=");
            if (r.Issued && r.Ankle.IssuedLocal==p.Local) V(b,r.Net).Append('|').Append(N(r.Ankle.BaseCap)).Append('|').Append(N(r.Ankle.SelectedCap));
            else b.Append("NA");
            if (r.Issued)
            {
                b.Append("/ankleDriveNm="); V(b,r.DriveTorque);
                if (r.Ankle.IssuedLocal==p.Local) { b.Append("/ankleRaw="); V(b,r.Ankle.Raw); }
            }
            var k=r.Shin; var s=k.Shin;
            b.Append("/kneeReceipt=").Append(!r.Attached ? "NotReceived" : k.Issue??(k.Measured ? s.State.ToString() : "Unmeasured"));
            if (k.Measured)
            {
                b.Append("/upperHip-upperKnee-lowerKneeM="); V(b,k.UpperHip).Append('|'); V(b,k.UpperKnee).Append('|'); V(b,k.LowerKnee);
                if (s.State==LeftShinForecast.Status.Predicted && k.Issue==null && s.Knee.Cap>0f)
                {
                    b.Append("/kneeRaw-net-cap="); V(b,s.Knee.Raw).Append('|'); V(b,s.Knee.Applied).Append('|').Append(N(s.Knee.Cap));
                    b.Append("/predLowerKnee-lowerAnkleM="); V(b,s.LowerKnee).Append('|'); V(b,s.LowerAnkle);
                }
            }
        }
    }
}
