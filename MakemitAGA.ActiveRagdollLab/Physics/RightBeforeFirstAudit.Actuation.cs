using System;
using System.Text;
using MakemitAGA.ActiveRagdollLab.Runtime;
using Frame = MakemitAGA.ActiveRagdollLab.Physics.LeftReleaseContact.Frame;
using H = MakemitAGA.ActiveRagdollLab.Physics.LeftHandoffHeight;
using Near = MakemitAGA.ActiveRagdollLab.Physics.RightNearGroundCandidate;
using Rescue = MakemitAGA.ActiveRagdollLab.Physics.RightFirstReadyRescue;
using Row = MakemitAGA.ActiveRagdollLab.Physics.RightFormalLoadAudit.Step;
using Load = MakemitAGA.ActiveRagdollLab.Physics.LeftHandoffAudit.Load;

namespace MakemitAGA.ActiveRagdollLab.Physics
{
    internal sealed partial class RightBeforeFirstAudit
    {
        // The first three active settings below retain the earlier selection rules for archived replays.
        internal enum Policy { Off, Observe050, Apply050, Apply090, ObserveNext090, ApplyNext090, ObserveShallowExit, ApplyShallowExit }
        internal const float ExpandedMaxDrop=.00090f;
        internal readonly Policy Setting;
        internal Rescue.Mode Arm => Setting switch {
            Policy.Apply050 or Policy.Apply090 or Policy.ObserveNext090 or Policy.ApplyNext090 or Policy.ObserveShallowExit or Policy.ApplyShallowExit => Rescue.Mode.Apply,
            Policy.Observe050 => Rescue.Mode.Observe, _ => Rescue.Mode.Off };
        internal bool TracksRecheck => Setting is Policy.ObserveNext090 or Policy.ApplyNext090 or Policy.ObserveShallowExit or Policy.ApplyShallowExit;
        private bool TracksShallow => Setting is Policy.ObserveShallowExit or Policy.ApplyShallowExit;
        internal static string ShallowMode(Policy p) => p==Policy.ApplyShallowExit ? "Apply" : p==Policy.ObserveShallowExit ? "Observe" : "Off";
        internal float MaxDrop => TracksRecheck || Setting==Policy.Apply090 ? ExpandedMaxDrop : Rescue.MaxDrop;
        internal string CapMm => Setting==Policy.Off ? "0" : MaxDrop==ExpandedMaxDrop ? "0.90" : "0.50";
        internal static string RecheckMode(Policy policy) => policy is Policy.ApplyNext090 or Policy.ApplyShallowExit or Policy.ObserveShallowExit ? "Apply" :
            policy==Policy.ObserveNext090 ? "Observe" : "Off";
        internal Rescue.Result FatalIssue { get; private set; }
        internal RightBeforeFirstAudit(Policy setting,Rescue.Mode shoeContinuation=Rescue.Mode.Off)
        {
            Setting=setting;
            ContinuationMode=shoeContinuation;
            if (shoeContinuation!=Rescue.Mode.Off) _continuationCounts=new int[(int)ContinuationState.Fault+1,3];
        }
        internal static Policy ForArm(string arm) => 
            PelvisDynamicReceiverIsolation.IsDynamicHipArm(arm) ? Policy.ObserveShallowExit : Policy.Off;

        private enum Actual { None, OwnerUnavailable, CommandFault, PostFirstIntervention, Unknown,
            ReleaseBeforeFirst, NoFirst, ReleaseBeforeSecond, NoFullAtSecond, FullNetZero, FullJoined }
        private readonly int[] _actualCounts=new int[(int)Actual.FullJoined+1];
        private int _outside, _observed, _writes, _ownerMiss, _writeFault, _publishFault;
        private double _joinedNs;

        internal Rescue.Result IssueSelected(in PhysicsStepContext step,int local,Policy live,Rescue.IFoot foot)
        {
            if (!Rescue.Safe(FatalIssue)) return FatalIssue;
            if (!Tracking || Arm==Rescue.Mode.Off || live!=Setting || _w.EarlyChecked ||
                _w.PhysicalAt!=0 || _row.Frame.Local!=local || !_row.Frame.Step.Matches(step) ||
                !Rescue.Same(_w.Choice.Frame,_row.Frame)) return Rescue.Result.None;
            if (_w.Recheck.State==RecheckState.VerifyOwner)
            {
                var check=Rescue.Issue(foot,_row.Frame,_w.Original,_w.Original,Rescue.Mode.Observe,0);
                _w.Coast.Owner(check==Rescue.Result.Observed);
                if (check==Rescue.Result.Observed) _w.Recheck.State=RecheckState.Waiting;
                else EndRecheck(RecheckState.TriggerOwnerUnavailable);
                return Rescue.Result.None;
            }
            if (!_w.CapControl && (!_w.Selected || _stage!=Stage.ReadFirst)) return Rescue.Result.None;
            _w.EarlyChecked=true;
            if (!_w.Scope.Matches(_w.Entry,_w.PriorPrecontact) && !_w.ShallowChoice) { _outside++; return Rescue.Result.None; }
            var net=_w.Original;
            net.y=_w.Seed.FootY;
            // A control must pass the same live ownership gate as a B write.
            // Observe checks that gate without issuing or publishing a command.
            var action=Rescue.Issue(foot,_row.Frame,_w.Original,net,_w.CapControl || _w.ShallowChoice && Setting==Policy.ObserveShallowExit ? Rescue.Mode.Observe : Arm,0);
            _w.EarlyAction=action;
            if (_w.CapControl) return action;
            switch (action)
            {
                case Rescue.Result.Observed: _observed++; break;
                case Rescue.Result.OwnerUnavailable: _ownerMiss++; break;
                case Rescue.Result.Applied: _writes++; break;
                case Rescue.Result.WriteFault: _writeFault++; break;
                case Rescue.Result.PublishFault: _writes++; _publishFault++; break;
            }
            if (Rescue.WroteOrAttempted(action))
            {
                _w.PhysicalAt=local;
                _w.Coast.Write(local);
                EndPair("PHYSICAL_198"); // Future actual endpoints already contain the physical change.
                if (!Rescue.Safe(action)) FatalIssue=action;
            }
            return action;
        }

        internal RightReturnHandoff.Write AppliedShoe(in Frame f) =>
            _w.EarlyAction==Rescue.Result.Applied && _w.PhysicalAt==f.Local && Rescue.Same(_w.Choice.Frame,f)
                ? new RightReturnHandoff.Write(RightReturnHandoff.Owner.BeforeFirst,_w.Original,_w.Seed.FootY) : default;

        private static bool Readable(in Row r) => r.Next==r.Frame.Local+1 && r.HasReading &&
            r.Rejected==0 && r.Unread==0 && r.Exit==0 && r.LoadsKnown && r.Gate!=null && r.Base!=null && !r.GeometryReadFault;
        private static bool ReleaseAfter(in Row r,in Window w) => r.Next>0 && r.Next==w.EndLocal;

        private static Actual ReadActual(in Window w)
        {
            if (w.EarlyAction==Rescue.Result.None) return Actual.None;
            if (w.EarlyAction==Rescue.Result.OwnerUnavailable) return Actual.OwnerUnavailable;
            if (!Rescue.Safe(w.EarlyAction)) return Actual.CommandFault;
            if (w.LateDuringReadback) return Actual.PostFirstIntervention;
            ref readonly var n=ref w.Choice;
            ref readonly var h1=ref w.ActualFirst;
            ref readonly var h2=ref w.ActualSecond;
            if (!Readable(n)) return Actual.Unknown;
            if (h1.Frame.Local==0) return ReleaseAfter(n,w) ? Actual.ReleaseBeforeFirst : Actual.Unknown;
            if (!h1.Frame.Follows(n.Frame) || n.Next!=h1.Frame.Local || !Readable(h1)) return Actual.Unknown;
            if (!Near.HasFirst(h1) || h1.Loads!=Load.Collider)
                return h1.Ready==0 && !h1.Eligible && h1.Loads==Load.Collider && h1.Gate!="WAIT_TWO_FIXED_SAMPLES" &&
                    h1.Gate!="ADMITTED" ? Actual.NoFirst : Actual.Unknown;
            if (h2.Frame.Local==0) return ReleaseAfter(h1,w) ? Actual.ReleaseBeforeSecond : Actual.Unknown;
            if (!h2.Frame.Follows(h1.Frame) || h1.Next!=h2.Frame.Local || !Readable(h2)) return Actual.Unknown;
            if (!Near.NewlyAdmitted(h2))
                return h2.Ready>=0 && h2.Ready<StanceLoadAdmission.ReadySamples && !h2.Eligible &&
                    h2.Loads==Load.Collider && h2.Gate!="ADMITTED" ? Actual.NoFullAtSecond : Actual.Unknown;
            if (!Near.ReadyGeometry(h2)) return Actual.Unknown;
            return h2.Joined ? Actual.FullJoined : Actual.FullNetZero;
        }
        private void CollectActuation(in Window w)
        {
            var outcome=ReadActual(w);
            CollectShallow(w,outcome);
            CollectBand(w,outcome);
            CollectRecheck(w,outcome);
            CollectForecast(w);
            if (outcome==Actual.None || w.CapControl) return;
            _actualCounts[(int)outcome]++;
            if (outcome==Actual.FullJoined) _joinedNs+=w.ActualSecond.Impulse;
        }
        private static void ActualStep(StringBuilder b,in Row r)
        {
            if (r.Frame.Local==0) { b.Append("NA"); return; }
            b.Append(r.Frame.Local).Append('|').Append(r.Gate??"NA").Append('|').Append(r.Ready).Append('|')
                .Append(r.LoadsKnown ? ((int)r.Loads).ToString() : "NA").Append('|').Append(Mm(r.Min)).Append('|')
                .Append(Mm(r.Pred)).Append('|').Append(Mm(r.Frame.Gap)).Append('|');
            Solve(b,r);
        }
        private void AppendActuation(StringBuilder b)
        {
            if (Arm==Rescue.Mode.Off) return;
            for (int j=0;j<_kept;j++)
            {
                ref var w=ref _witnesses[j];
                AppendForecast(b,w);
                if (_continuationCounts!=null) AppendContinuation(b,w);
                AppendRecheck(b,w);
                AppendShallow(b,w);
                if (!w.EarlyChecked && !w.CapControl) continue;
                var proof=w.Scope;
                b.Append("\nRIGHT_SHOE_BEFORE_FIRST_V041980/arm=").Append(Arm).Append("/capMm=").Append(CapMm)
                    .Append("/band=").Append(w.Band).Append("/entry-choice=").Append(w.Entry.Local)
                    .Append('|').Append(w.Choice.Frame.Local).Append("/epoch-root-body-floor=").Append(w.Entry.Step.Epoch)
                    .Append('|').Append(w.Entry.Root).Append('|').Append(w.Entry.Body).Append('|').Append(w.Entry.Floor)
                    .Append("/linked-origin-end-local-solves-unloaded-readable=").Append(w.PriorPrecontact).Append('|')
                    .Append(proof.Origin).Append('|').Append(proof.Reason).Append('|').Append(proof.CloseLocal)
                    .Append('|').Append(proof.Solves).Append('|').Append(proof.Verified).Append('|').Append(proof.Callbacks)
                    .Append("/scope=").Append(proof.Matches(w.Entry,w.PriorPrecontact) ? "ADJACENT_VERIFIED" : w.ShallowChoice ? "SHALLOW_EXIT_VERIFIED" : "OUTSIDE")
                    .Append("/action=").Append(w.CapControl && w.EarlyAction==Rescue.Result.Observed ? (w.Recheck.State==RecheckState.Qualified ? "WITHHELD_AT_RECHECK" : "WITHHELD_AT_CAP") : w.EarlyAction.ToString()).Append("/originalXYZ-selectedY-base-selectedCap=")
                    .Append(N(w.Original.x)).Append('|').Append(N(w.Original.y)).Append('|').Append(N(w.Original.z))
                    .Append('|').Append(N(w.Seed.FootY)).Append('|').Append(N(w.Cap)).Append('|').Append(N(w.SelectedCap))
                    .Append("/forecastH1-offset-min-pred-gapMm=").Append(Mm(w.Seed.End.FootY)).Append('|').Append(Mm(w.Seed.Min))
                    .Append('|').Append(Mm(w.Seed.Projected)).Append('|').Append(Mm(w.Seed.Gap));
                b.Append("/N="); ActualStep(b,w.Choice);
                b.Append("/H1="); ActualStep(b,w.ActualFirst);
                b.Append("/H2="); ActualStep(b,w.ActualSecond);
                var result=ReadActual(w);
                b.Append("/immediate=").Append(result).Append("/H2JoinedSignedNs=").Append(result==Actual.FullJoined ? N(w.ActualSecond.Impulse) : "NA")
                    .Append("/windowFirstJoined-count-signedNs=").Append(w.FirstJoined).Append('|').Append(w.Joined).Append('|').Append(N(w.Signed))
                    .Append("/end-local=").Append(w.End).Append('|').Append(w.EndLocal);
            }
            AppendBandAndForecastTotals(b);
            if (_continuationCounts!=null) AppendContinuationTotals(b);
            AppendRecheckTotals(b);
            AppendShallowTotals(b);
            b.Append("\nRIGHT_SHOE_BEFORE_FIRST_SUMMARY_V041980/arm=").Append(Arm).Append("/capMm=").Append(CapMm)
                .Append("/outside-observed-returnedWrites-ownerMiss-writeFault-publishFault=").Append(_outside).Append('|')
                .Append(_observed).Append('|').Append(_writes).Append('|').Append(_ownerMiss).Append('|').Append(_writeFault).Append('|').Append(_publishFault)
                .Append("/immediateH2Joined-signedNs=").Append(_actualCounts[(int)Actual.FullJoined]).Append('|').Append(N(_joinedNs)).Append("/outcomes=");
            for (int j=1;j<_actualCounts.Length;j++)
                b.Append((Actual)j).Append('=').Append(_actualCounts[j]).Append(',');
        }
    }

    internal sealed partial class RightFormalLoadAudit
    {
        internal RightFirstReadyRescue.Result CompleteShoe(in PhysicsStepContext step,int local,in H.Input input,string liveArm,
            Rescue.IFoot foot,Rescue.SeedReceipt? seed,RightBeforeFirstAudit.FollowReceipt? follow,in H.Input? measuredEndpoint=null)
        {
            return CompleteShoe(step,local,input,RightBeforeFirstAudit.ForArm(liveArm),Rescue.ForArm(liveArm),foot,seed,follow,Rescue.ForArm(liveArm),measuredEndpoint,
                RightBeforeFirstAudit.ContinuationForArm(liveArm),sameRunArm:_shoeArm==null || _shoeArm==liveArm);
        }

        internal Rescue.Result CompleteShoe(in PhysicsStepContext step,int local,in H.Input input,
            RightBeforeFirstAudit.Policy earlyMode,Rescue.Mode postMode,Rescue.IFoot foot,
            Rescue.SeedReceipt? seed,RightBeforeFirstAudit.FollowReceipt? follow,Rescue.Mode postBand=Rescue.Mode.Off,in H.Input? measuredEndpoint=null,
            Rescue.Mode liveContinuation=Rescue.Mode.Off,bool sameRunArm=true)
        {
            var early=BeforeFirst;
            if (early!=null && !Rescue.Safe(early.FatalIssue)) return early.FatalIssue;
            if (FirstReady!=null && !Rescue.Safe(FirstReady.LastResult)) return FirstReady.LastResult;
            if (!sameRunArm) return Rescue.Result.None;
            if (early!=null && early.Arm!=Rescue.Mode.Off && earlyMode!=early.Setting) return Rescue.Result.None;
            if (FirstReady!=null && FirstReady.AdditionalMode!=postBand) return Rescue.Result.None;
            if (early!=null && early.ContinuationMode!=Rescue.Mode.Off && early.ContinuationMode!=liveContinuation)
                return Rescue.Result.None;

            if (early!=null && early.WantsContinuationEndpoint(step,local))
                early.ReadContinuation(measuredEndpoint ?? input);

            // Compute a read-only choice from this PRE before issuing either policy. The old
            // policy retains its own native 1/2 eligibility on a window held at A's cap.
            if (early!=null && early.Wants(step,local,out _))
            {
                try { early.Visit(step,local,input,seed,follow); }
                catch { early.Break(false); }
            }
            var pre=early?.IssueSelected(step,local,earlyMode,foot) ?? Rescue.Result.None;
            if (Rescue.WroteOrAttempted(pre))
            {
                FirstReady?.SuppressAfterEarlyWrite(step,local);
                NoteShoeWrite(step,local,true,pre==Rescue.Result.Applied ? early.AppliedShoe(_pending.Frame) : default);
                return pre;
            }
            var post=FirstReady?.Visit(step,local,input,postMode,foot,seed,postBand) ?? Rescue.Result.None;
            if (post!=Rescue.Result.None) NoteFirstReady(step,local,post);
            if (early!=null && early.WantsForecast(step,local))
            {
                try { early.CaptureForecast(input,post,FirstReady); }
                catch { early.ForecastFault(); }
                var continuation=early.IssueContinuation(input,post,foot,out var write);
                if (Rescue.WroteOrAttempted(continuation))
                    NoteShoeWrite(step,local,false,write);
                if (continuation!=Rescue.Result.None) return continuation;
            }
            return post==Rescue.Result.None ? pre : post;
        }
    }
}
