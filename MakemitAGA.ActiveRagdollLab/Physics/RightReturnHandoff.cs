using System;
using UnityEngine;
using Budget = MakemitAGA.ActiveRagdollLab.Physics.RightReturnBudget;
using Height = MakemitAGA.ActiveRagdollLab.Physics.LeftHandoffHeight;
using Near = MakemitAGA.ActiveRagdollLab.Physics.RightNearGroundCandidate;
using Row = MakemitAGA.ActiveRagdollLab.Physics.RightFormalLoadAudit.Step;
using Load = MakemitAGA.ActiveRagdollLab.Physics.LeftHandoffAudit.Load;

namespace MakemitAGA.ActiveRagdollLab.Physics
{
    // Stop-time replay of a previously selected 214 seed. The original callbacks stay on
    // their original trajectory. A native zero is a condition for examining the next pose.
    internal static class RightReturnHandoff
    {
        // One micrometre of agreement on the original measured endpoint for replay
        // comparisons and rebasing a known write. This is diagnostic precision.
        internal const float NativeReadbackTolerance=.000001f;
        internal enum Owner { None, BeforeFirst, FirstReady, FirstReadyAdjacent, Continuation }
        internal readonly struct Write
        {
            internal readonly Owner By;
            internal readonly Vector3 Original;
            internal readonly float NetY;
            internal Write(Owner by,Vector3 original,float netY) { By=by; Original=original; NetY=netY; }
        }

        internal enum End { Open, Pair, NoReceipt, Clock, Motion, UnknownContact, NativeNonzero,
            NativeLoad, BudgetCut, ReadCut, Horizon, CompetingWrite, UnknownWrite, ProjectionDt, NativeEndpointMismatch,
            OldLawUnresolved, ExtraAfterHandoff, ReleaseAtWrite, Release, Censored }

        internal struct Decision
        {
            internal Near.Trial Selected, Old;
            internal Budget.Ordinary PD;
            internal string Gate;
            internal float Min, Pred, Gap;
            internal float ExtraShin => Selected.End.LowerY-PD.ShinY;
            internal float ExtraShoe => Selected.End.FootY-PD.ShoeY;
            internal bool OrdinaryOnly => Selected.Issued && ExtraShin==0f && ExtraShoe==0f;
        }

        internal static Decision Decide(in Row row,in Height.Input input,in Near.Offset before,bool first)
        {
            var d=new Decision();
            d.Selected=Budget.Plan(row,input,before,first,out d.PD);
            if (!d.Selected.Issued) return d;

            // Both legacy issuers require a Shift on this very PRE, including the adjacent
            // over-cap recheck and the post-first 1/2 case. Hold rules out a request in either
            // state machine. A Shift is only a geometric proposal, never proof of permission.
            var r=row;
            float dt=r.Frame.Step.Dt;
            r.Min+=before.FootY;
            r.Pred+=before.FootY+before.FootV*dt;
            r.GapY+=before.FootY-before.LowerY;
            r.Frame.Gap=MathF.Sqrt(r.GapXZ*r.GapXZ+r.GapY*r.GapY);
            // This caller stops at the second adjacent qualifying PRE, before any new plan.
            r.Gate=!Near.InBand(r.Min) ? "WAIT_CLEARANCE" : !Near.InBand(r.Pred) ? "WAIT_PREDICTED_CLEARANCE" :
                r.Frame.Gap>StanceLoadAdmission.MaxAnchorMeters ? "WAIT_ANCHOR" : "WAIT_TWO_FIXED_SAMPLES";
            r.Ready=r.Gate=="WAIT_TWO_FIXED_SAMPLES" ? 1 : 0;
            var i=input;
            i.KneeGap.y+=before.LowerY;
            i.FreeKnee.y+=d.PD.ShinY;
            i.FreeDelta.y+=d.PD.ShoeY-d.PD.ShinY;
            i.FreeSole+=d.PD.ShoeY;
            i.FreeProjected+=2f*d.PD.ShoeY-before.FootY;
            i.Knee.Raw.y=d.PD.KneeRawAy; i.Knee.Issued.y=d.PD.KneeAy;
            i.Ankle.Raw.y=d.PD.ShoeRawAy; i.Ankle.Issued.y=d.PD.ShoeAy;
            d.Gate=r.Gate;
            d.Min=i.FreeSole; d.Pred=i.FreeProjected; d.Gap=i.FreeDelta.magnitude;
            d.Old=Near.Plan(r,i,default,false);
            return d;
        }

        private static bool Exact(Vector3 a,Vector3 b) => a.x==b.x && a.y==b.y && a.z==b.z;

        // The receipt is copied from the physical owner's applied-and-published witness for
        // this exact foot/floor/PRE. A bare attempt bit cannot identify the native offset.
        private static bool NativeOffset(in Row r,in Height.Input i,out float y)
        {
            y=0f;
            var w=r.ShoeWrite;
            bool pre=w.By==Owner.BeforeFirst && RightHighClearanceChoice.NativeHigh(r);
            bool post=(w.By==Owner.FirstReady || w.By==Owner.FirstReadyAdjacent) && Near.HasFirst(r);
            if (!(pre || post) || !Exact(w.Original,i.Ankle.Issued) || !float.IsFinite(w.NetY)) return false;
            var old=Near.Plan(r,i,default,false);
            if (old.State!=Near.Status.Shift || old.KneeY!=i.Knee.Issued.y || old.End.LowerY!=0f ||
                old.End.LowerV!=0f || old.FootY!=w.NetY || w.NetY>=w.Original.y) return false;
            float dt=r.Frame.Step.Dt;
            y=(w.NetY-w.Original.y)*dt*dt*MathF.Max(0f,1f-i.Ankle.Drag*dt);
            if (w.By==Owner.FirstReadyAdjacent && !(old.End.FootY < -RightFirstReadyRescue.MaxDrop)) return false;
            float cap=w.By==Owner.FirstReady ? RightFirstReadyRescue.MaxDrop : RightBeforeFirstAudit.ExpandedMaxDrop;
            return old.End.FootY<0f && old.End.FootY>=-cap && y<0f &&
                MathF.Abs(old.End.FootY-y)<=NativeReadbackTolerance;
        }

        // The projected minimum uses the next PRE's dt; the stored free projection uses
        // the previous dt. Only compare these native predictions at equal fixed intervals.
        internal struct Closure
        {
            internal float Sole, Projected, AnkleY, AnkleXZ, Knee;
            internal float Max => MathF.Max(MathF.Max(Sole,Projected),MathF.Max(Knee,MathF.Max(AnkleY,AnkleXZ)));
        }
        internal static Closure CompareNative(in Row next,in Height.Input now,in Height.Input old,float y)
        {
            float planar=MathF.Sqrt(old.FreeDelta.x*old.FreeDelta.x+old.FreeDelta.z*old.FreeDelta.z);
            return new Closure {
                Sole=MathF.Abs(next.Min-(old.FreeSole+y)), Projected=MathF.Abs(next.Pred-(old.FreeProjected+2f*y)),
                AnkleY=MathF.Abs(next.GapY-(old.FreeDelta.y+y)), AnkleXZ=MathF.Abs(next.GapXZ-planar),
                Knee=(now.KneeGap-old.FreeKnee).magnitude
            };
        }

        internal struct Lane
        {
            internal End Reason;
            internal int Last, First, Second, Solves, ExtraSolves, OrdinarySolves, Overlap, Rebased;
            internal bool DidPlan, DidRead, CheckedWrite, Compared;
            internal float RemovedY;
            internal Closure Errors;
            private bool _shinChanged;
            internal Near.Read Read;
            internal Decision Plan;
            private Row _previous;
            private Height.Input _input;

            // An actual later write or callback is consulted only while closing its solve.
            internal void Visit(in Row row,bool captured,in Height.Input input)
            {
                DidRead=DidPlan=CheckedWrite=Compared=false;
                if (Reason!=End.Open) return;
                Last=row.Frame.Local;
                bool first=Solves==0;
                if (!row.Frame.ClockValid || !first && (_previous.Next!=Last || !row.Frame.Follows(_previous.Frame)))
                { Reason=End.Clock; return; }
                if (!first)
                {
                    if (!_previous.HasReading || _previous.Unread!=0 || _previous.Rejected!=0 || _previous.Exit!=0 ||
                        !double.IsFinite(_previous.Impulse)) { Reason=End.UnknownContact; return; }
                    if (_previous.Nonzero!=0 || _previous.Impulse!=0d) { Reason=End.NativeNonzero; return; }
                    if (_previous.ShoeWriteAttempt)
                    {
                        CheckedWrite=true; Overlap=_previous.Frame.Local; RemovedY=float.NaN;
                    }
                }
                if (row.Motion!="STEADY") { Reason=End.Motion; return; }
                if (!captured) { Reason=End.NoReceipt; return; }
                var prior=Plan.Selected;
                if (!first)
                {
                    if (CheckedWrite)
                    {
                        if (_previous.ShoeWrite.By==Owner.Continuation || Rebased!=0 || Solves!=2 || _shinChanged || !Plan.OrdinaryOnly)
                        { Reason=End.CompetingWrite; return; }
                        if (Plan.Old.State!=Near.Status.Hold) { Reason=End.OldLawUnresolved; return; }
                        if (!NativeOffset(_previous,_input,out float dy)) { Reason=End.UnknownWrite; return; }
                        RemovedY=dy;
                        // ReadNext below independently checks current peer, bodies, floor, caps and gate.
                        var ev=Near.Evidence(row,input);
                        if (ev!=Near.Status.Hold)
                        {
                            DidRead=true;
                            Read=new Near.Read { State=ev, Min=float.NaN, Projected=float.NaN, Gap=float.NaN };
                            Reason=End.ReadCut; return;
                        }
                        if (row.Frame.Step.Dt!=_input.Step.Dt) { Reason=End.ProjectionDt; return; }
                        Compared=true;
                        Errors=CompareNative(row,input,_input,dy);
                        if (!float.IsFinite(Errors.Max) || Errors.Max>NativeReadbackTolerance)
                        { Reason=End.NativeEndpointMismatch; return; }
                        // The measured next pose already contains the native shoe impulse. Express
                        // the virtual offset and its velocity against that measured pose exactly once.
                        prior.End.FootY-=dy;
                        prior.End.FootV-=dy/_previous.Frame.Step.Dt;
                    }
                    DidRead=true;
                    Read=Near.ReadNext(_previous,_input,prior,row,input);
                    if (Read.State!=Near.Status.VerifiedGeometry && Read.State!=Near.Status.GeometryOutside ||
                        Read.Min<Height.GuardLow || Read.Projected<Height.GuardLow || Read.Gap>Height.GuardGap ||
                        MathF.Abs(prior.End.FootY)>Near.MaxShift)
                    { Reason=End.ReadCut; return; }
                    if (CheckedWrite) Rebased=Overlap;
                    if (Read.State==Near.Status.VerifiedGeometry)
                    {
                        if (First!=0) { Second=Last; Reason=End.Pair; return; }
                        First=Last;
                    }
                    else First=0;
                    if (Rebased!=0 && First==0) { Reason=End.ReadCut; return; }
                    if (Solves>=Budget.MaxSolves || Solves>=2 && First==0) { Reason=End.Horizon; return; }
                }
                if (!row.LoadsKnown || row.Loads!=Load.Collider || row.Eligible) { Reason=End.NativeLoad; return; }
                DidPlan=true;
                Plan=Decide(row,input,first ? default : prior.End,first);
                if (!Plan.Selected.Issued) { Reason=End.BudgetCut; return; }
                // Once a measured write was removed, follow ordinary PD only. A further command
                // would require a new ownership and load experiment on the changed trajectory.
                if (Rebased!=0 && !Plan.OrdinaryOnly) { Reason=End.ExtraAfterHandoff; return; }
                if (Plan.OrdinaryOnly && Plan.Old.State!=Near.Status.Hold) { Reason=End.OldLawUnresolved; return; }
                if (Plan.OrdinaryOnly) OrdinarySolves++; else ExtraSolves++;
                _shinChanged|=Plan.Selected.End.LowerY!=0f || Plan.Selected.End.LowerV!=0f;
                Solves++;
                _previous=row; _input=input;
            }

            internal void Close(bool release)
            {
                if (Reason!=End.Open) return;
                if (!release) { Reason=End.Censored; return; }
                if (!_previous.HasReading || _previous.Unread!=0 || _previous.Rejected!=0 ||
                    _previous.Exit!=0 || !double.IsFinite(_previous.Impulse)) Reason=End.UnknownContact;
                else if (_previous.Nonzero!=0 || _previous.Impulse!=0d) Reason=End.NativeNonzero;
                else if (_previous.ShoeWriteAttempt) { Overlap=_previous.Frame.Local; Reason=End.ReleaseAtWrite; }
                else Reason=End.Release;
            }
        }
    }
}
