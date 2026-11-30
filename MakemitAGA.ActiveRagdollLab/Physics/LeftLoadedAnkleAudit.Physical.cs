using System;
using System.Text;
using MakemitAGA.ActiveRagdollLab.Runtime;
using UnityEngine;
using Rise = MakemitAGA.ActiveRagdollLab.Physics.LeftSupportAnkleRise;
using Brake = MakemitAGA.ActiveRagdollLab.Physics.LeftLoadedAnkleBrake;
using Frame = MakemitAGA.ActiveRagdollLab.Physics.LeftReleaseContact.Frame;

namespace MakemitAGA.ActiveRagdollLab.Physics
{
    internal sealed partial class LeftLoadedAnkleAudit
    {
        private struct PhysicalEvent
        {
            internal Frame Origin;
            internal int Lower, GroundHistory, Last, Solves, GroundReads, Upward, JointReads;
            internal Vector3 Ankle;
            internal float Rate, Forecast, PeakAnkle, PeakKnee, PeakHip;
            internal double GroundY;
            internal Brake.Trial Trial;
            internal Brake.Issue Issue;
            internal Observation Latest, LastPeer;
            internal Frame PeerEndpoint;
            internal int RightExpected, RightVisited, RightLoaded, RightGroundRead, RightPointReads;
            internal float RightPeak;
            internal int LastRightMask;
            internal bool LastRightVisited;
            internal float LastRightAnkle, LastRightImpulse, LastLeftImpulse;
            internal Vector3 LastJoints;
            internal double RightGroundY;
            internal bool Consumed, RightScope;
            internal Brake.Mode LiveMode;
            internal string End;
            internal UpwardLimitStep FirstLimit, SecondLimit, ThirdLimit;
            internal int LastAmended;
            internal TravelRow BrakeEnd, FirstOrdinary;
            internal LimitEndpoint FirstFree;
        }

        internal readonly Brake.Mode PhysicalMode;
        private readonly PhysicalEvent[] _physical;
        private readonly int[] _issues=new int[(int)Brake.Issue.EvidenceFault+1];
        private int _physicalCount, _activePhysical=-1, _lastEndedPhysical=-1, _upwardRun;
        private Brake.Issue _fatal;
        private bool _usedPhysicalWindow, _pulseInBout;
        private const int RequiredGroundSteps=5;

        private void BeginPhysical(in Frame f,in Interval now,float rate,float forecast)
        {
            if (PhysicalMode==Brake.Mode.Off || _usedPhysicalWindow) return;
            // Keep the first crossing throughout this continuous full-load bout, even if a
            // correction cools the forecast and a later one crosses again. No retried pulse.
            _usedPhysicalWindow=true;
            _activePhysical=Math.Min(_physicalCount++,DetailCapacity-1);
            _physical[_activePhysical]=new PhysicalEvent { Origin=f, Lower=now.Pre.Lower,
                Ankle=now.Solve.After, Rate=rate, Forecast=forecast, GroundHistory=_upwardRun, Last=f.Local };
        }

        private bool PhysicalOrigin(in Frame f) => _activePhysical>=0 && !_physical[_activePhysical].Consumed &&
            Same(_physical[_activePhysical].Origin,f);

        private bool WantsPhysicalContext(in Frame f) => _activePhysical>=0 && _physical[_activePhysical].Last==f.Local &&
            !_physical[_activePhysical].Latest.Commands.Frame.Step.Matches(f.Step);

        private static bool PendingPeer(in Observation o,in PhysicsStepContext step)
        {
            var from=o.Commands.Frame.Step;
            return !o.RightVisited && o.Commands.Right.Foot.Valid && from.Epoch==step.Epoch && from.Sequence+1==step.Sequence;
        }
        private bool NeedsPhysicalPeer(int slot,in PhysicsStepContext step)
        {
            if (slot<0) return false;
            ref var e=ref _physical[slot];
            return (slot==_activePhysical && PendingPeer(e.Latest,step)) ||
                (e.PeerEndpoint.Step.Matches(step) && PendingPeer(e.LastPeer,step));
        }
        private bool WantsPhysicalPeer(in PhysicsStepContext step) => !_closed &&
            (NeedsPhysicalPeer(_activePhysical,step) || NeedsPhysicalPeer(_lastEndedPhysical,step));

        private void RecordPhysicalPeer(in Frame f,bool captured,in Rise.Solve solve)
        {
            if (_activePhysical>=0) JoinPhysicalPeer(ref _physical[_activePhysical],f,captured,solve,true);
            if (_lastEndedPhysical>=0 && _lastEndedPhysical!=_activePhysical)
                JoinPhysicalPeer(ref _physical[_lastEndedPhysical],f,captured,solve,false);
        }

        private static void JoinPhysicalPeer(ref PhysicalEvent e,in Frame f,bool captured,in Rise.Solve solve,bool active)
        {
            if (active && PendingPeer(e.Latest,f.Step)) ReadPeer(ref e.Latest,f,captured,solve);
            if (!e.PeerEndpoint.Step.Matches(f.Step) || !e.PeerEndpoint.Source.Matches(f.Source) || !PendingPeer(e.LastPeer,f.Step)) return;
            ReadPeer(ref e.LastPeer,f,captured,solve);
            if (!e.LastPeer.RightVisited) return;
            CountPhysicalPeer(ref e,e.LastPeer);
            // A limit or the first ordinary endpoint may already have been published by the left leg.
            PatchPeer(ref e.FirstLimit.After,e); PatchPeer(ref e.SecondLimit.After,e);
            PatchPeer(ref e.ThirdLimit.After,e); PatchPeer(ref e.FirstFree,e);
        }

        private static void PatchPeer(ref LimitEndpoint endpoint,in PhysicalEvent e)
        {
            if (endpoint.Local==e.PeerEndpoint.Local) endpoint.RightAnkle=e.LastRightAnkle;
        }

        private static void CountPhysicalPeer(ref PhysicalEvent e,in Observation peer)
        {
            e.LastRightVisited=true; e.RightVisited++;
            if (peer.RightAnkleKnown)
            { e.LastRightAnkle=peer.RightAnkle; e.RightPointReads++; e.RightPeak=Math.Max(e.RightPeak,peer.RightAnkle); }
            if (peer.RightImpulseKnown)
            { e.LastRightImpulse=peer.RightImpulse; e.RightGroundRead++; e.RightGroundY+=peer.RightImpulse; }
        }

        internal bool PhysicalTrajectory => _pulseInBout;

        internal Brake.Issue DecidePhysical(in Brake.Context current,Brake.Mode live,Brake.IPair owner,
            Brake.Mode liveLimit=Brake.Mode.Off,Brake.Mode liveReserve=Brake.Mode.Off)
        {
            if (Brake.Failed(_fatal)) return _fatal;
            if (_closed || !_pending || !Same(_pre.Frame,current.Frame) || _activePhysical<0) return Brake.Issue.None;
            if (!PhysicalOrigin(current.Frame)) return DecideUpwardLimit(current,live,liveLimit,liveReserve,owner);
            ref var e=ref _physical[_activePhysical];
            e.Consumed=true; // before owner read or either native call
            var c=current;
            c.HistoryGround=e.GroundHistory>=RequiredGroundSteps;
            e.Trial=Brake.ChooseBuffered(c,e.Ankle,e.Rate);
            e.LiveMode=live;
            e.RightScope=Brake.RightUnloaded(c);
            if (e.Lower!=c.Lower || !e.RightScope || liveLimit!=UpwardLimitMode || ReserveMode!=liveReserve ||
                (ReserveMode!=Brake.Mode.Off && liveLimit!=Brake.Mode.Apply))
                e.Issue=Brake.Issue.Rejected;
            else
                e.Issue=Brake.Submit(PhysicalMode,live,c,e.Trial,owner);
            if (e.Issue==Brake.Issue.Applied) e.LastAmended=current.Frame.Local;
            _issues[(int)e.Issue]++;
            _pulseInBout|=Brake.Attempted(e.Issue);
            if (Brake.Failed(e.Issue)) _fatal=e.Issue;
            return e.Issue;
        }

        internal Brake.Issue FailPhysicalEvidence()
        {
            if (Brake.Failed(_fatal)) return _fatal;
            if (_activePhysical>=0)
            {
                ref var e=ref _physical[_activePhysical];
                if (e.Origin.Local==_pre.Frame.Local)
                {
                    if (e.Issue==Brake.Issue.Applied) _issues[(int)e.Issue]--;
                    e.Issue=Brake.Issue.EvidenceFault;
                }
                else
                {
                    ref var limit=ref (e.FirstLimit.Local==_pre.Frame.Local ? ref e.FirstLimit :
                        ref (e.SecondLimit.Local==_pre.Frame.Local ? ref e.SecondLimit : ref e.ThirdLimit));
                    if (limit.Local==_pre.Frame.Local && limit.Issue==Brake.Issue.Applied)
                    {
                        _limitIssues[(int)limit.Issue]--;
                        limit.Issue=Brake.Issue.EvidenceFault;
                        _limitIssues[(int)limit.Issue]++;
                        if (limit.ReserveIssue==Brake.Issue.Applied)
                        {
                            _reserveIssues[(int)Brake.Issue.Applied]--;
                            limit.ReserveIssue=Brake.Issue.EvidenceFault;
                            _reserveIssues[(int)limit.ReserveIssue]++;
                        }
                        return _fatal=limit.Issue;
                    }
                }
            }
            _issues[(int)Brake.Issue.EvidenceFault]++;
            return _fatal=Brake.Issue.EvidenceFault;
        }

        private void PhysicalInterval(in Interval i)
        {
            if (PhysicalMode==Brake.Mode.Off) return;
            _upwardRun=i.Solve.ReadImpulse && float.IsFinite(i.Solve.GroundY) && i.Solve.GroundY>0f ?
                Math.Min(_upwardRun+1,RequiredGroundSteps) : 0;
            if (_activePhysical<0) return;
            ref var e=ref _physical[_activePhysical];
            if (i.Pre.Frame.Local!=e.Last || i.Pre.Lower!=e.Lower || i.End.Step.Epoch!=e.Origin.Step.Epoch) return;
            ref var peer=ref e.Latest;
            e.RightExpected++;
            bool same=Same(peer.Commands.Frame,i.Pre.Frame);
            e.LastRightMask=same && peer.Commands.PeerMaskKnown ? (int)peer.Commands.RightMask : -1;
            e.LastRightVisited=false; e.LastRightAnkle=e.LastRightImpulse=float.NaN;
            e.LastLeftImpulse=i.Solve.ReadImpulse ? i.Solve.GroundY : float.NaN;
            e.LastJoints=new Vector3(i.Solve.After.magnitude,i.Points.Known ? i.Points.Knee.magnitude : float.NaN,
                i.Points.Known ? i.Points.Hip.magnitude : float.NaN);
            e.PeerEndpoint=i.End; e.LastPeer=same ? peer : default;
            if (same)
            {
                if (peer.Commands.Right.Loaded) e.RightLoaded++;
                if (peer.RightVisited && peer.RightEndStep.Matches(i.End.Step) && peer.RightEndSource.Matches(i.End.Source))
                    CountPhysicalPeer(ref e,peer);
                else e.LastPeer.RightVisited=false;
            }
            e.Last=i.End.Local;
            e.Solves++;
            RecordLimitEndpoint(ref e,i,same);
            e.PeakAnkle=Math.Max(e.PeakAnkle,i.Solve.After.magnitude);
            if (i.Points.Known)
            {
                e.JointReads++;
                e.PeakKnee=Math.Max(e.PeakKnee,i.Points.Knee.magnitude);
                e.PeakHip=Math.Max(e.PeakHip,i.Points.Hip.magnitude);
            }
            if (!i.Solve.ReadImpulse || !float.IsFinite(i.Solve.GroundY)) return;
            e.GroundReads++;
            e.GroundY+=i.Solve.GroundY;
            if (i.Solve.GroundY>0f) e.Upward++;
        }

        private void EndPhysical(End reason,bool ankleGate=false)
        {
            _upwardRun=0;
            if (_activePhysical<0) return;
            ref var e=ref _physical[_activePhysical];
            e.End=ankleGate ? "AnkleGate" : reason.ToString();
            if (!e.Consumed) _issues[(int)Brake.Issue.None]++;
            _lastEndedPhysical=_activePhysical; _activePhysical=-1;
        }

        private static string ForceReceipts(Brake.Issue issue) => issue switch {
            Brake.Issue.LowerFault => "Unknown|NotCalled",
            Brake.Issue.UpperFault => "Returned|Unknown",
            Brake.Issue.Applied or Brake.Issue.PublishFault or Brake.Issue.EvidenceFault => "Returned|Returned",
            _ => "NotCalled|NotCalled"
        };

        private void AppendPhysical(StringBuilder b)
        {
            for (int i=0;i<Math.Min(_physicalCount,DetailCapacity);i++)
            {
                ref var e=ref _physical[i];
                b.Append("\nLEFT_LOADED_BRAKE_V042030/epoch-shared-local-source=").Append(e.Origin.Step.Epoch)
                    .Append('|').Append(e.Origin.Step.Sequence).Append('|').Append(e.Origin.Local).Append('|').Append(e.Origin.Source.Sequence)
                    .Append("/floor-lower-foot=").Append(e.Origin.Floor).Append('|').Append(e.Lower).Append('|').Append(e.Origin.Body)
                    .Append("/upwardHistory-gap-forecast2Mm=").Append(e.GroundHistory).Append('|').Append(Mm(e.Ankle.magnitude)).Append('|').Append(Mm(e.Forecast))
                    .Append("/choice-issue=").Append(e.Trial.State).Append('|').Append(e.Issue)
                    .Append("/liveArm-rightUnloaded=").Append(e.Consumed ? e.LiveMode.ToString() : "NA")
                    .Append('|').Append(e.Consumed ? e.RightScope.ToString() : "NA")
                    .Append("/lower-upperNative=").Append(ForceReceipts(e.Issue))
                    .Append("/plannedKneeNetA-upperDeltaA=").Append(e.Trial.State==Brake.Status.Feasible ? V(e.Trial.Net)+"|"+V(e.Trial.UpperDeltaA) : "NA|NA")
                    .Append("/downA-speedLimit=").Append(e.Trial.State==Brake.Status.Feasible ? N(e.Trial.DownA) : "NA")
                    .Append('|').Append(e.Trial.BudgetKnown ? N(e.Trial.VelocityLimit) : "NA")
                    .Append("/end-local=").Append(e.End??"Open").Append('|').Append(e.Last)
                    .Append("/actualSteps-groundRead-upward-signedNs=").Append(e.Solves).Append('|').Append(e.GroundReads)
                    .Append('|').Append(e.Upward).Append('|').Append(e.GroundReads>0 ? e.GroundY.ToString("G9",System.Globalization.CultureInfo.InvariantCulture) : "NA")
                    .Append("/lastActualAnkle-knee-hipMm-leftGroundNs=").Append(e.Solves>0 ?
                        Mm(e.LastJoints.x)+"|"+Mm(e.LastJoints.y)+"|"+Mm(e.LastJoints.z)+"|"+N(e.LastLeftImpulse) : "NA|NA|NA|NA")
                    .Append("/lastRightMask-visited-ankleMm-groundNs=").Append(e.Solves>0 ?
                        (e.LastRightMask>=0 ? e.LastRightMask.ToString() : "NA")+"|"+e.LastRightVisited+"|"+Mm(e.LastRightAnkle)+"|"+N(e.LastRightImpulse) : "NA|NA|NA|NA")
                    .Append("/rightExpected-visited-loaded-groundRead-signedNs=").Append(e.RightExpected).Append('|').Append(e.RightVisited)
                    .Append('|').Append(e.RightLoaded).Append('|').Append(e.RightGroundRead).Append('|').Append(e.RightGroundRead>0 ? N((float)e.RightGroundY) : "NA")
                    .Append("/rightAnkleReads-peakMm=").Append(e.RightPointReads).Append('|').Append(e.RightPointReads>0 ? Mm(e.RightPeak) : "NA")
                    .Append("/peakActualAnkle-knee-hipMm-jointReads=").Append(e.Solves>0 ? Mm(e.PeakAnkle) : "NA").Append('|')
                    .Append(e.JointReads>0 ? Mm(e.PeakKnee)+"|"+Mm(e.PeakHip) : "NA|NA").Append('|').Append(e.JointReads);
                AppendLimitSteps(b,e);
                AppendBrakeTravel(b,e);
            }
            b.Append("\nLEFT_LOADED_BRAKE_SUMMARY_V042030/mode=").Append(PhysicalMode).Append("/firstWarnings=").Append(_physicalCount)
                .Append("/observed-applied=").Append(_issues[(int)Brake.Issue.Observed]).Append('|').Append(_issues[(int)Brake.Issue.Applied])
                .Append("/noContext-rejected-ownerUnavailable=").Append(_issues[0]).Append('|').Append(_issues[(int)Brake.Issue.Rejected])
                .Append('|').Append(_issues[(int)Brake.Issue.OwnerUnavailable]).Append("/lower-upper-publishFault=")
                .Append(_issues[(int)Brake.Issue.LowerFault]).Append('|').Append(_issues[(int)Brake.Issue.UpperFault]).Append('|').Append(_issues[(int)Brake.Issue.PublishFault])
                .Append("/postWriteEvidenceFault=").Append(_issues[(int)Brake.Issue.EvidenceFault])
                .Append("/omitted=").Append(Math.Max(0,_physicalCount-DetailCapacity));
            AppendLimitSummary(b);
        }
    }
}
