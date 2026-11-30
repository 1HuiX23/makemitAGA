using System;
using System.Text;
using Row = MakemitAGA.ActiveRagdollLab.Physics.RightFormalLoadAudit.Step;
using Near = MakemitAGA.ActiveRagdollLab.Physics.RightNearGroundCandidate;
using Rescue = MakemitAGA.ActiveRagdollLab.Physics.RightFirstReadyRescue;
using Load = MakemitAGA.ActiveRagdollLab.Physics.LeftHandoffAudit.Load;

namespace MakemitAGA.ActiveRagdollLab.Physics
{
    internal sealed partial class RightBeforeFirstAudit
    {
        private static bool FreeSolve(in Row r) => Readable(r) && r.Frame.Floor!=0 && r.Formal &&
            r.Authorized==r.Frame.Floor && r.Loads==Load.Collider && !r.Eligible && r.Nonzero==0 &&
            (r.Enter>0 || r.Stay>0);
        internal static bool ZeroFormal(in Row r) => FreeSolve(r) && r.Ready==0;

        // Reconcile a shared seed with this PRE's actually issued acceleration and forecast.
        internal static bool SameShoeCommand(in Row r,in LeftHandoffHeight.Input i,in Near.Trial trial)
        {
            float dt=r.Frame.Step.Dt;
            float y=(trial.FootY-i.Ankle.Issued.y)*dt*dt*MathF.Max(0f,1f-i.Ankle.Drag*dt);
            const float rounding=.0000001f;
            return MathF.Abs(y-trial.End.FootY)<=rounding && MathF.Abs(y-trial.End.FootV*dt)<=rounding &&
                MathF.Abs(i.FreeSole+y-trial.Min)<=rounding && MathF.Abs(i.FreeProjected+2f*y-trial.Projected)<=rounding;
        }

        // An oversized, otherwise valid shoe-only seed is bracketed by the original
        // issued vector and the feasible net. Test a single 0.90 mm pulse inside that
        // segment. At later PREs, only the retained vertical velocity is propagated.
        private enum CoastState { None, PendingOwner, Reading, Complete, NoOwner, Physical, Receipt, Geometry, Range, WindowEnded }
        private struct CoastPoint
        {
            internal int Local;
            internal float Min, Pred, Gap;
            internal bool InBand => Near.InBand(Min) && Near.InBand(Pred) && Gap<=StanceLoadAdmission.MaxAnchorMeters;
        }

        private struct CoastWitness
        {
            internal int Start, Seen, Mask, LostNative;
            internal CoastState State;
            internal CoastPoint One, Two, Three;
            private float _drag, _y, _velocity;
            internal CoastWitness(in Row r,float drag)
            {
                this=default; Start=r.Frame.Local; _drag=drag;
                State=float.IsFinite(drag) && drag>=0f && r.Frame.Step.Dt>0f ? CoastState.PendingOwner : CoastState.Range;
            }
            internal void Owner(bool verified)
            {
                if (State==CoastState.PendingOwner) State=verified ? CoastState.Reading : CoastState.NoOwner;
            }
            internal void Write(int local)
            {
                if (State==CoastState.Reading && local>=Start) State=CoastState.Physical;
            }
            internal void Close()
            {
                if (State==CoastState.PendingOwner) State=CoastState.NoOwner;
                else if (State==CoastState.Reading) State=CoastState.WindowEnded;
            }
            internal void Read(in Row prior,in Row row,int physicalAt)
            {
                if (State==CoastState.PendingOwner) { State=CoastState.NoOwner; return; }
                if (State!=CoastState.Reading) return;
                if (physicalAt!=0 && physicalAt<row.Frame.Local) { State=CoastState.Physical; return; }
                if (prior.Frame.Local!=Start+Seen || prior.Next!=row.Frame.Local || !row.Frame.Follows(prior.Frame) ||
                    !FreeSolve(prior)) { State=CoastState.Receipt; return; }
                float dt=prior.Frame.Step.Dt, nextDt=row.Frame.Step.Dt;
                if (!(dt>0f && dt<=.1f && nextDt>0f && nextDt<=.1f) || !row.Frame.FreshSequence ||
                    !(row.Frame.Age>=0f && row.Frame.Age<=StanceLoadAdmission.MaxAgeSeconds) ||
                    row.Motion!="STEADY" || !row.Strong || !row.Identity || !row.FivePoints || !row.Inside ||
                    row.Geometry!="GATE" || row.GeometryReadFault || row.Base!="READY" || !row.Formal ||
                    row.Authorized!=row.Frame.Floor || !row.LoadsKnown || row.Loads!=Load.Collider || row.Eligible ||
                    row.Gate is not ("WAIT_CLEARANCE" or "WAIT_PREDICTED_CLEARANCE" or "WAIT_ANCHOR" or "WAIT_TWO_FIXED_SAMPLES") ||
                    !float.IsFinite(row.Min) || !float.IsFinite(row.Pred) || !float.IsFinite(row.GapY) ||
                    !float.IsFinite(row.GapXZ) || row.GapXZ<0f)
                { State=CoastState.Geometry; return; }
                if (Seen==0) { _y=-ExpandedMaxDrop; _velocity=_y/dt; }
                else { _velocity*=MathF.Max(0f,1f-_drag*dt); _y+=_velocity*dt; }
                if (!float.IsFinite(_y) || MathF.Abs(_y)>Near.MaxShift) { State=CoastState.Range; return; }
                float y=row.GapY+_y;
                var p=new CoastPoint { Local=row.Frame.Local, Min=row.Min+_y, Pred=row.Pred+_y+_velocity*nextDt,
                    Gap=MathF.Sqrt(y*y+row.GapXZ*row.GapXZ) };
                if (!float.IsFinite(p.Min) || !float.IsFinite(p.Pred) || !float.IsFinite(p.Gap))
                { State=CoastState.Range; return; }
                if (p.InBand) Mask|=1<<Seen;
                else if (Near.HasFirst(row)) LostNative++;
                if (Seen==0) One=p; else if (Seen==1) Two=p; else Three=p;
                if (++Seen==3) State=CoastState.Complete;
            }
        }

        private int _shallowEntries, _shallowChoices, _shallowObserved, _shallowWrites, _shallowImmediate;
        private int _coastStarts, _coastComplete, _coastDelayed, _coastPhysical, _coastPositive, _coastUnknown, _coastLoss;
        private readonly int[] _coastEnds=new int[(int)CoastState.WindowEnded+1];
        private void CollectShallow(in Window w,Actual outcome)
        {
            if (w.ShallowEntry) _shallowEntries++;
            if (w.ShallowChoice)
            {
                _shallowChoices++;
                if (w.EarlyAction==Rescue.Result.Observed) _shallowObserved++;
                if (w.EarlyAction==Rescue.Result.Applied) _shallowWrites++;
                if (outcome==Actual.FullJoined) _shallowImmediate++;
            }
            var c=w.Coast;
            if (c.Start==0) return;
            _coastStarts++; _coastLoss+=c.LostNative; _coastEnds[(int)c.State]++;
            if (c.State==CoastState.Physical) _coastPhysical++;
            if (c.State==CoastState.Complete)
            {
                _coastComplete++;
                if (c.Mask==6 && w.PhysicalAt==0)
                {
                    _coastDelayed++;
                    if (w.Joined>0) _coastPositive++;
                    else if (w.UnknownSolves!=0) _coastUnknown++;
                }
            }
        }

        private static void CoastEndpoint(StringBuilder b,in CoastPoint p)
        {
            if (p.Local==0) { b.Append("NA"); return; }
            b.Append(p.Local).Append('|').Append(Mm(p.Min)).Append('|').Append(Mm(p.Pred)).Append('|').Append(Mm(p.Gap));
        }
        private static void AppendShallow(StringBuilder b,in Window w)
        {
            if (w.ShallowEntry)
                b.Append("\nRIGHT_SHALLOW_EXIT_V042020/entry-close-closeMinMm=").Append(w.Entry.Local).Append('|').Append(w.Scope.CloseLocal)
                    .Append('|').Append(Mm(w.Scope.CloseMinimum)).Append("/candidate-cleanPrior=").Append(w.ShallowChoice ? w.Choice.Frame.Local : 0)
                    .Append('|').Append(w.ShallowChoice ? w.AtShallowChoice : w.CleanBefore).Append("/priorBroken=").Append(w.FormalHistoryBroken)
                    .Append("/physicalAt=").Append(w.PhysicalAt).Append("/action=").Append(w.EarlyAction).Append("/nativeOutcome=").Append(ReadActual(w))
                    .Append("/first-full-joined-count-signedNs=").Append(w.FirstReady).Append('|').Append(w.FirstFull).Append('|')
                    .Append(w.FirstJoined).Append('|').Append(w.Joined).Append('|').Append(N(w.Signed));
            ref readonly var c=ref w.Coast;
            if (c.Start==0) return;
            b.Append("\nRIGHT_CAPPED_COAST_V042020/entry-origin=").Append(w.Entry.Local).Append('|').Append(c.Start)
                .Append("/state-count-bandMask=").Append(c.State).Append('|').Append(c.Seen).Append('|').Append(c.Mask)
                .Append("/H1-local-min-pred-ankleMm="); CoastEndpoint(b,c.One);
            b.Append("/H2="); CoastEndpoint(b,c.Two); b.Append("/H3="); CoastEndpoint(b,c.Three);
            b.Append("/nativeFirstLost-writeAt-windowJoined-signedNs=").Append(c.LostNative).Append('|').Append(w.PhysicalAt)
                .Append('|').Append(w.Joined).Append('|').Append(N(w.Signed));
        }
        private void AppendShallowTotals(StringBuilder b)
        {
            if (!TracksShallow) return;
            b.Append("\nRIGHT_SHALLOW_EXIT_SUMMARY_V042020/mode=").Append(ShallowMode(Setting)).Append("/entries-choices-observed-applied-immediateJoined=")
                .Append(_shallowEntries).Append('|').Append(_shallowChoices).Append('|').Append(_shallowObserved).Append('|')
                .Append(_shallowWrites).Append('|').Append(_shallowImmediate);
            b.Append("\nRIGHT_CAPPED_COAST_SUMMARY_V042020/starts-complete-cutByWrite=").Append(_coastStarts).Append('|').Append(_coastComplete)
                .Append('|').Append(_coastPhysical).Append("/delayedPairUntouched-ofWhichNaturallyJoined=").Append(_coastDelayed).Append('|').Append(_coastPositive)
                .Append("/delayedKnownNoJoin-unknown=").Append(_coastDelayed-_coastPositive-_coastUnknown).Append('|').Append(_coastUnknown)
                .Append("/nativeFirstGeometryLosses=").Append(_coastLoss).Append("/closures=");
            for (int j=1;j<_coastEnds.Length;j++)
                if (_coastEnds[j]>0) b.Append((CoastState)j).Append('=').Append(_coastEnds[j]).Append(',');
            b.Append("/authority=READ_ONLY_GEOMETRY_FIXED_OTHER_INPUTS");
        }
    }
}
