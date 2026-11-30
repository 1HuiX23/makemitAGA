using System.Text;
using UnityEngine;
using Brake = MakemitAGA.ActiveRagdollLab.Physics.LeftLoadedAnkleBrake;

namespace MakemitAGA.ActiveRagdollLab.Physics
{
    internal sealed partial class LeftLoadedAnkleAudit
    {
        internal readonly Brake.Mode UpwardLimitMode, ReserveMode;
        private readonly int[] _reserveIssues=new int[(int)Brake.Issue.EvidenceFault+1];
        private readonly int[] _limitIssues=new int[(int)Brake.Issue.EvidenceFault+1];

        private struct LimitEndpoint
        {
            internal int Local, RightMask;
            internal Vector3 Joints;
            internal float LeftGround, RightAnkle, NormalCommand;
        }

        private struct UpwardLimitStep
        {
            internal int Local, Source;
            internal float Gap, Requested;
            internal Brake.Trial Trial;
            internal Brake.Issue Issue;
            internal bool Continuous;
            internal LimitEndpoint After;
            internal TravelRow Travel;
            internal bool ReserveChecked;
            internal float Rate, Forecast;
            internal Brake.Trial Reserve;
            internal Brake.Issue ReserveIssue;
        }

        private static ref UpwardLimitStep LimitSlot(ref PhysicalEvent e,int followingStep)
        {
            if (followingStep==1) return ref e.FirstLimit;
            if (followingStep==2) return ref e.SecondLimit;
            return ref e.ThirdLimit;
        }

        private Brake.Status LimitContinuity(in PhysicalEvent e,in Brake.Context c,Brake.Mode live,Brake.Mode limit)
        {
            if (PhysicalMode!=live || UpwardLimitMode!=limit) return Brake.Status.ArmMismatch;
            ref readonly var previous=ref e.Latest.Commands;
            if (e.Solves==2 && !e.FirstLimit.Continuous) return Brake.Status.Missing;
            if (!_previous.Known || !Same(_previous.End,c.Frame) || !Same(_previous.Pre.Frame,previous.Frame) ||
                !c.Frame.Follows(previous.Frame) || c.Lower!=e.Lower || c.Upper!=previous.Upper ||
                c.Hips.Parent!=previous.Hips.Parent || c.Hips.Right!=previous.Hips.Right ||
                c.Mass!=previous.Mass || c.UpperMass!=previous.UpperMass ||
                c.LowerDrag!=previous.LowerDrag || c.UpperDrag!=previous.UpperDrag) return Brake.Status.Clock;
            if (!(_upwardRun>0 && float.IsFinite(e.LastLeftImpulse) && e.LastLeftImpulse>0f)) return Brake.Status.GroundEvidence;
            if (!e.LastRightVisited || !float.IsFinite(e.LastRightAnkle) || e.LastRightMask!=0 ||
                !Brake.RightUnloaded(c) || !c.Right.Foot.Follows(previous.Right.Foot)) return Brake.Status.Peer;
            if (!HipPointPairMobility.V(e.LastJoints)) return Brake.Status.Missing;
            return Brake.Status.Feasible;
        }

        private Brake.Issue DecideUpwardLimit(in Brake.Context current,Brake.Mode live,Brake.Mode liveLimit,Brake.Mode liveReserve,Brake.IPair owner)
        {
            ref var e=ref _physical[_activePhysical];
            if (UpwardLimitMode==Brake.Mode.Off || e.Issue!=Brake.Issue.Applied || e.Solves is <1 or >3 ||
                e.Last!=current.Frame.Local || current.Frame.Local-e.Origin.Local!=e.Solves ||
                current.Frame.Step.Sequence-e.Origin.Step.Sequence!=e.Solves) return Brake.Issue.None;
            bool carry=e.Solves==3;
            if (carry && (ReserveMode==Brake.Mode.Off ||
                e.FirstLimit.ReserveIssue is not (Brake.Issue.Applied or Brake.Issue.Observed) ||
                e.FirstLimit.Issue!=Brake.Issue.Applied || e.SecondLimit.Issue!=Brake.Issue.Applied ||
                !e.SecondLimit.Continuous)) return Brake.Issue.None;
            ref var slot=ref LimitSlot(ref e,e.Solves);
            if (slot.Local!=0) return Brake.Issue.None;
            slot.Local=e.Last; // Claim this exact solve before either native call. A later solve cannot retry it.
            slot.Source=current.Frame.Source.Sequence;
            slot.Gap=_previous.Solve.After.magnitude;
            slot.Requested=current.Commands ? Vector3.Dot(current.Issued,current.Normal) : float.NaN;
            var c=current;
            slot.Trial.State=ReserveMode==liveReserve ? LimitContinuity(e,c,live,liveLimit) : Brake.Status.ArmMismatch;
            if (slot.Trial.State==Brake.Status.Feasible)
            {
                c.HistoryGround=true;
                slot.Trial=Brake.ChooseUpwardLimit(c,_previous.Solve.Before,_previous.Solve.After);
            }
            bool selected=false;
            if (ReserveMode!=Brake.Mode.Off && e.Solves!=2)
            {
                slot.ReserveChecked=true;
                slot.Reserve=Brake.ChooseReserve(c,_previous.Solve.Before,_previous.Solve.After,
                    _previous.Pre.Frame.Step.Dt,slot.Trial,!carry,out slot.Rate,out slot.Forecast);
                selected=slot.Reserve.State==Brake.Status.Feasible;
                slot.ReserveIssue=Brake.Submit(ReserveMode,liveReserve,c,slot.Reserve,owner);
                _reserveIssues[(int)slot.ReserveIssue]++;
            }
            // In B a selected pair replaces the old pair at this solve. A's comparison has no native writes.
            if (carry || (selected && ReserveMode==Brake.Mode.Apply))
            {
                slot.Trial=slot.Reserve;
                slot.Issue=slot.ReserveIssue;
            }
            else slot.Issue=Brake.Submit(UpwardLimitMode,liveLimit,c,slot.Trial,owner);
            if (Brake.Attempted(slot.Issue))
            {
                e.LastAmended=current.Frame.Local;
                e.FirstFree=default;
            }
            // Budget and direction can change on the next solve. A broken ownership or receipt chain ends the option.
            slot.Continuous=slot.Issue is Brake.Issue.Applied or Brake.Issue.Observed ||
                slot.Trial.State is Brake.Status.NoUpwardCommand or Brake.Status.AnkleNotSeparating or Brake.Status.SpeedLimit
                    or Brake.Status.Budget or Brake.Status.KneeLimit or Brake.Status.HipLimit;
            _limitIssues[(int)slot.Issue]++;
            if (Brake.Failed(slot.Issue)) _fatal=slot.Issue;
            return slot.Issue;
        }

        private void RecordLimitEndpoint(ref PhysicalEvent e,in Interval i,bool sameCommand)
        {
            if (e.Issue!=Brake.Issue.Applied) return;
            if (e.Solves==1 && i.Pre.Frame.Local==e.Origin.Local)
                e.BrakeEnd=new TravelRow(i);
            ref var c=ref e.Latest.Commands;
            if (i.Pre.Frame.Local==e.LastAmended+1 && sameCommand && c.Commands && !c.Concurrent &&
                float.IsFinite(Vector3.Dot(c.Issued,c.Normal))) e.FirstOrdinary=new TravelRow(i);
            if (UpwardLimitMode==Brake.Mode.Off || e.Solves is <2 or >5) return;
            var result=new LimitEndpoint { Local=i.End.Local, Joints=e.LastJoints, LeftGround=e.LastLeftImpulse,
                RightMask=e.LastRightMask, RightAnkle=e.LastRightAnkle,
                NormalCommand=sameCommand && c.Commands ? Vector3.Dot(c.Issued,c.Normal) : float.NaN };
            if (ReserveMode==Brake.Mode.Off)
            {
                if (e.Solves==4) e.FirstFree=result;
            }
            else if (sameCommand && c.Commands && i.Pre.Frame.Local==e.LastAmended+1) e.FirstFree=result;
            if (e.Solves<=4)
            {
                ref var slot=ref LimitSlot(ref e,e.Solves-1);
                if (slot.Local==i.Pre.Frame.Local)
                {
                    slot.After=result;
                    if (slot.Issue==Brake.Issue.Applied) slot.Travel=new TravelRow(i);
                }
            }
        }

        private static void AppendLimitEndpoint(StringBuilder b,in LimitEndpoint v)
        {
            if (v.Local==0) { b.Append("NA"); return; }
            b.Append(v.Local).Append('|').Append(Mm(v.Joints.x)).Append('|').Append(Mm(v.Joints.y)).Append('|').Append(Mm(v.Joints.z))
                .Append('|').Append(N(v.LeftGround)).Append('|').Append(v.RightMask>=0 ? v.RightMask.ToString() : "NA")
                .Append('|').Append(Mm(v.RightAnkle));
        }

        private void AppendLimitSteps(StringBuilder b,in PhysicalEvent e)
        {
            if (UpwardLimitMode==Brake.Mode.Off || e.Issue!=Brake.Issue.Applied) return;
            for (int h=1;h<=3;h++)
            {
                ref readonly var s=ref (h==1 ? ref e.FirstLimit : ref (h==2 ? ref e.SecondLimit : ref e.ThirdLimit));
                if (s.Local==0) continue;
                b.Append("\nLEFT_KNEE_UPWARD_LIMIT_V042040/origin-h-local-source=").Append(e.Origin.Local).Append('|').Append(h)
                    .Append('|').Append(s.Local).Append('|').Append(s.Source).Append("/mode=").Append(h==3 ? ReserveMode : UpwardLimitMode)
                    .Append("/choice-issue=").Append(s.Trial.State).Append('|').Append(s.Issue)
                    .Append("/preAnkleMm-requestedNormalA-speedLimit=").Append(Mm(s.Gap)).Append('|').Append(N(s.Requested)).Append('|')
                    .Append(s.Trial.BudgetKnown ? N(s.Trial.VelocityLimit) : "NA")
                    .Append("/net-lowerA-upperDeltaA=").Append(s.Trial.State==Brake.Status.Feasible ? V(s.Trial.Net)+"|"+V(s.Trial.UpperDeltaA) : "NA|NA")
                    .Append("/lower-upperNative=").Append(ForceReceipts(s.Issue))
                    .Append("/end-ankle-knee-hipMm-leftGroundNs-rightMask-ankleMm=");
                AppendLimitEndpoint(b,s.After);
                if (s.ReserveChecked)
                {
                    b.Append("\nLEFT_KNEE_RESERVE_V042050/origin-h-local=").Append(e.Origin.Local).Append('|').Append(h).Append('|').Append(s.Local)
                        .Append("/mode-choice-issue=").Append(ReserveMode).Append('|').Append(s.Reserve.State).Append('|').Append(s.ReserveIssue)
                        .Append("/gapMm-rateMps-forecastMm=").Append(Mm(s.Gap)).Append('|').Append(N(s.Rate)).Append('|').Append(Mm(s.Forecast))
                        .Append("/requestedUp-extraDown-speedLimit=").Append(N(s.Requested)).Append('|')
                        .Append(s.Reserve.BudgetKnown ? N(s.Reserve.ExtraNormalA)+"|"+N(s.Reserve.VelocityLimit) : "NA|NA")
                        .Append("/reserveNative=").Append(ForceReceipts(s.ReserveIssue))
                        .Append("/actualNative=").Append(ForceReceipts(s.Issue)).Append("/end-ankle-knee-hipMm-leftGroundNs-rightMask-ankleMm=");
                    AppendLimitEndpoint(b,s.After);
                }
            }
            b.Append("\nLEFT_KNEE_UPWARD_RECOVERY_V042040/origin=").Append(e.Origin.Local)
                .Append("/firstFreeEnd-ankle-knee-hipMm-leftGroundNs-rightMask-ankleMm=");
            AppendLimitEndpoint(b,e.FirstFree);
            b.Append("/firstFreeNormalA=").Append(e.FirstFree.Local>0 ? N(e.FirstFree.NormalCommand) : "NA");
        }

        private void AppendLimitSummary(StringBuilder b)
        {
            if (ReserveMode!=Brake.Mode.Off)
                b.Append("\nLEFT_KNEE_RESERVE_SUMMARY_V042050/mode=").Append(ReserveMode)
                    .Append("/observed-applied-rejected-ownerUnavailable=").Append(_reserveIssues[(int)Brake.Issue.Observed]).Append('|')
                    .Append(_reserveIssues[(int)Brake.Issue.Applied]).Append('|').Append(_reserveIssues[(int)Brake.Issue.Rejected]).Append('|')
                    .Append(_reserveIssues[(int)Brake.Issue.OwnerUnavailable])
                    .Append("/lower-upper-publish-evidenceFault=").Append(_reserveIssues[(int)Brake.Issue.LowerFault]).Append('|')
                    .Append(_reserveIssues[(int)Brake.Issue.UpperFault]).Append('|').Append(_reserveIssues[(int)Brake.Issue.PublishFault])
                    .Append('|').Append(_reserveIssues[(int)Brake.Issue.EvidenceFault]);
            b.Append("\nLEFT_KNEE_UPWARD_LIMIT_SUMMARY_V042040/mode=").Append(UpwardLimitMode)
                .Append("/observed-applied=").Append(_limitIssues[(int)Brake.Issue.Observed]).Append('|').Append(_limitIssues[(int)Brake.Issue.Applied])
                .Append("/rejected-ownerUnavailable=").Append(_limitIssues[(int)Brake.Issue.Rejected]).Append('|').Append(_limitIssues[(int)Brake.Issue.OwnerUnavailable])
                .Append("/lower-upper-publish-evidenceFault=").Append(_limitIssues[(int)Brake.Issue.LowerFault]).Append('|')
                .Append(_limitIssues[(int)Brake.Issue.UpperFault]).Append('|').Append(_limitIssues[(int)Brake.Issue.PublishFault]).Append('|')
                .Append(_limitIssues[(int)Brake.Issue.EvidenceFault]);
        }
    }
}
