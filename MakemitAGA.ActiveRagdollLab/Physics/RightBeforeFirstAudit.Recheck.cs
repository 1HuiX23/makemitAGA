using System.Text;
using Near = MakemitAGA.ActiveRagdollLab.Physics.RightNearGroundCandidate;
using Rescue = MakemitAGA.ActiveRagdollLab.Physics.RightFirstReadyRescue;
using Row = MakemitAGA.ActiveRagdollLab.Physics.RightFormalLoadAudit.Step;

namespace MakemitAGA.ActiveRagdollLab.Physics
{
    internal sealed partial class RightBeforeFirstAudit
    {
        private enum RecheckState { None, VerifyOwner, Waiting, Ready, TriggerOwnerUnavailable, MissingOwnerCheck,
            WindowEnded, PriorSolveUnknown, HighEnded, MissedCommand, NoShift, InvalidCandidate, StillOverCap,
            OtherIntervention, Qualified }
        private struct RecheckWitness
        {
            internal int First, Next;
            internal float FirstOffset, NextOffset;
            internal Near.Status Candidate;
            internal RecheckState State;
        }

        private readonly int[] _recheckStates=new int[(int)RecheckState.Qualified+1];
        private int _recheckControls, _recheckWrites, _recheckOwnerMiss, _recheckFaults, _recheckJoined,
            _recheckWindowJoined, _recheckNoJoin, _recheckUnknown, _recheckLaterWrite;
        private double _recheckJoinedNs;

        private static bool HasWitness(in Window w) => w.Selected || w.PhysicalAt!=0 || w.CapControl ||
            w.Forecast.PostScope==Rescue.BandScope.Qualified;

        // Pre has closed the original solve and kept the window only across consecutive stamps
        // of the same root, foot, floor and continuity. A gap or release ends it before this call.
        private void OpenRecheck(in Row row)
        {
            ref var r=ref _w.Recheck;
            if (r.State!=RecheckState.Waiting) { EndRecheck(RecheckState.MissingOwnerCheck); return; }
            r.Next=row.Frame.Local;
            if (_closed.Frame.Local!=r.First || _closed.Next!=r.Next || !row.Frame.Follows(_closed.Frame) || !Readable(_closed))
            { EndRecheck(RecheckState.PriorSolveUnknown); return; }
            if (row.Motion!="STEADY" || !RightHighClearanceChoice.NativeHigh(row))
            { EndRecheck(RecheckState.HighEnded); return; }
            r.State=RecheckState.Ready;
        }

        private void EndRecheck(RecheckState state)
        {
            _w.Recheck.State=state;
            _stage=Stage.Done;
        }

        private void CollectRecheck(in Window w,Actual outcome)
        {
            if (w.Recheck.First==0) return;
            _recheckStates[(int)w.Recheck.State]++;
            if (w.Recheck.State!=RecheckState.Qualified) return;
            if (w.EarlyAction==Rescue.Result.Observed) _recheckControls++;
            else if (w.EarlyAction==Rescue.Result.Applied) _recheckWrites++;
            else
            {
                if (w.EarlyAction==Rescue.Result.OwnerUnavailable) _recheckOwnerMiss++;
                else if (!Rescue.Safe(w.EarlyAction)) _recheckFaults++;
                else _recheckUnknown++;
                return;
            }
            if (outcome==Actual.FullJoined) { _recheckJoined++; _recheckJoinedNs+=w.ActualSecond.Impulse; }
            if ((w.CapControl && w.PhysicalAt!=0) || Rescue.WroteOrAttempted(w.Continuation.Action)) _recheckLaterWrite++;
            else if (w.Joined>0) _recheckWindowJoined++;
            else if (w.UnknownSolves>0) _recheckUnknown++;
            else _recheckNoJoin++;
        }

        private static void AppendRecheck(StringBuilder b,in Window w)
        {
            ref readonly var r=ref w.Recheck;
            if (r.First==0) return;
            b.Append("\nRIGHT_SHOE_RECHECK_V042000/entry-first-next=").Append(w.Entry.Local).Append('|').Append(r.First).Append('|').Append(r.Next)
                .Append("/original-next-offsetMm=").Append(Mm(r.FirstOffset)).Append('|').Append(r.Candidate==Near.Status.Shift ? Mm(r.NextOffset) : "NA")
                .Append("/nextTrial=").Append(r.Candidate).Append("/result=").Append(r.State)
                .Append("/action=").Append(w.EarlyAction).Append("/nativeFirst-full-joined=").Append(w.FirstReady).Append('|').Append(w.FirstFull).Append('|').Append(w.FirstJoined)
                .Append("/windowJoined-signedNs=").Append(w.Joined).Append('|').Append(N(w.Signed))
                .Append("/end-local=").Append(w.End).Append('|').Append(w.EndLocal);
        }

        private void AppendRecheckTotals(StringBuilder b)
        {
            if (!TracksRecheck) return;
            b.Append("\nRIGHT_SHOE_RECHECK_SUMMARY_V042000/mode=").Append(RecheckMode(Setting)).Append("/states=");
            for (int j=(int)RecheckState.TriggerOwnerUnavailable;j<_recheckStates.Length;j++)
                b.Append((RecheckState)j).Append('=').Append(_recheckStates[j]).Append(',');
            b.Append("/controls-writes-ownerMiss-fault=").Append(_recheckControls).Append('|').Append(_recheckWrites).Append('|')
                .Append(_recheckOwnerMiss).Append('|').Append(_recheckFaults).Append("/immediateJoined-signedNs=").Append(_recheckJoined)
                .Append('|').Append(N(_recheckJoinedNs)).Append("/windowJoined-noJoin-unknown-postFirst=").Append(_recheckWindowJoined)
                .Append('|').Append(_recheckNoJoin).Append('|').Append(_recheckUnknown).Append('|').Append(_recheckLaterWrite);
        }
    }
}
