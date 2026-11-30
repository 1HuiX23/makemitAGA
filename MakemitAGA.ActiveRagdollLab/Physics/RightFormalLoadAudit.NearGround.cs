using System;
using System.Text;
using MakemitAGA.ActiveRagdollLab.Runtime;
using Height = MakemitAGA.ActiveRagdollLab.Physics.LeftHandoffHeight;
using Near = MakemitAGA.ActiveRagdollLab.Physics.RightNearGroundCandidate;
using Load = MakemitAGA.ActiveRagdollLab.Physics.LeftHandoffAudit.Load;

namespace MakemitAGA.ActiveRagdollLab.Physics
{
    internal sealed partial class RightFormalLoadAudit
    {
        private struct Sample
        {
            internal bool Captured, HasFollow;
            internal Height.Input Input;
            internal Near.Parts Parts;
            internal Near.Trial Seed, Follow;
        }

        // The row index belongs to the native audit. No copy of its contact lifecycle or clock.
        private readonly Sample[] _near;
        private int _nearFaults;
        private readonly string _shoeArm;
        internal RightFormalLoadAudit(bool withNearGround=false, bool withHighClearance=false,
            RightFirstReadyRescue.Mode firstReady=RightFirstReadyRescue.Mode.Off,bool beforeFirst=false,
            RightBeforeFirstAudit.Policy earlyPolicy=RightBeforeFirstAudit.Policy.Off, bool landingPhase=false, RightFirstReadyRescue.Mode postBand=RightFirstReadyRescue.Mode.Off,
            RightFirstReadyRescue.Mode shoeContinuation=RightFirstReadyRescue.Mode.Off,bool entryRebound=false,string shoeArm=null)
        {
            _shoeArm=shoeArm;
            _entryRebound=entryRebound;
            if (landingPhase) LandingPhase = new RightLandingPhaseAudit();
            if (beforeFirst) BeforeFirst=new RightBeforeFirstAudit(earlyPolicy,shoeContinuation);
            if (firstReady!=RightFirstReadyRescue.Mode.Off) FirstReady=new RightFirstReadyRescue(firstReady,postBand);
            if (withHighClearance) _high = new RightHighClearanceChoice[WindowLimit];
            if (withNearGround || withHighClearance) _near = new Sample[WindowLimit * DetailLimit];
        }
        private void AppendSwingFormal(StringBuilder b,RightSwingDescentAudit.FormalCursor cursor,int start,int count)
        {
            var end=RightSwingDescentAudit.End.EndOfRecords;
            int local=0;
            if (_near!=null)
                for (int n=0;n<count;n++)
                {
                    ref var row=ref _details[start+n];
                    ref var receipt=ref _near[start+n];
                    local=row.Frame.Local;
                    end=RightSwingDescentAudit.AdvanceFormal(ref cursor,row,receipt.Captured,receipt.Input,receipt.Parts);
                    if (end!=RightSwingDescentAudit.End.Open) break;
                }
            if (end==RightSwingDescentAudit.End.Open) end=RightSwingDescentAudit.End.EndOfRecords;
            b.Append("/swingFormalEnd=").Append(end).Append("/swingSeed-lastFormal-reads-firstPair-pairs=")
                .Append(cursor.Seed).Append('|').Append(local).Append('|').Append(cursor.Reads)
                .Append('|').Append(cursor.Geometry.FirstTrial).Append('|').Append(cursor.Geometry.Trial);
            cursor.Geometry.Append(b);
        }

        internal bool NearGroundEnabled => _near != null;
        internal void NearGroundFault() { _nearFaults++; }
        private static bool MovingOrdinary(in Window w) => w.Kind == Start.Ordinary &&
            FootLandingOpportunityAudit.ClassifySource(w.Motion) == FootLandingOpportunityAudit.SourceKind.Motion;

        internal bool WantsNearGround(in PhysicsStepContext step,int local,out bool endpointOnly)
        {
            endpointOnly=false;
            if (!NearGroundEnabled || !Listening || !_pending.Frame.Step.Matches(step) || _pending.Frame.Local != local) return false;
            ref var w=ref _windows[_active];
            if (!MovingOrdinary(w) || w.FirstFull != 0 || w.Seen < 1 || w.Seen > DetailLimit ||
                _near[_active*DetailLimit+w.Seen-1].Captured) return false;
            endpointOnly=!_pending.LoadsKnown || _pending.Loads != Load.Collider || _pending.Eligible;
            return true;
        }

        internal RightFirstReadyRescue.SeedReceipt? AttachNearGround(in PhysicsStepContext step,int local,in Height.Input input,in Near.Parts parts) =>
            AttachNearGround(step,local,input,parts,out _);

        internal RightFirstReadyRescue.SeedReceipt? AttachNearGround(in PhysicsStepContext step,int local,in Height.Input input,in Near.Parts parts,
            out RightBeforeFirstAudit.FollowReceipt? sameStateFollow)
        {
            sameStateFollow=null;
            if (!WantsNearGround(step,local,out _)) return null;
            int n=_windows[_active].Seen-1;
            int index=_active*DetailLimit+n;
            var s=new Sample { Input=input, Parts=parts };
            s.Seed=Near.Plan(_pending,input,default,n==0);
            if (HighClearanceEnabled) _high[_active].Consider(local,s.Seed.State);
            if (n>0)
            {
                ref var prev=ref _near[index-1];
                ref var closed=ref _details[index-1];
                if (prev.Captured && prev.Seed.Issued && !Near.HasFirst(closed) &&
                    Near.ReadNext(closed,prev.Input,prev.Seed,_pending,input).State==Near.Status.VerifiedGeometry)
                {
                    // The first hypothetical sample has just been read. Choose the next net
                    // command using only data that exist now, before this solve's callbacks.
                    s.Follow=Near.Plan(_pending,input,prev.Seed.End,false);
                    s.HasFollow=true;
                    if (BeforeFirst!=null)
                        sameStateFollow=new RightBeforeFirstAudit.FollowReceipt(closed.Frame,_pending.Frame,prev.Seed.End,s.Follow);
                }
            }
            s.Captured=true;
            _near[index]=s;
            return new RightFirstReadyRescue.SeedReceipt(_pending.Frame,s.Seed);
        }

        private Near.Read Endpoint(int index,int limit,in Near.Trial trial)
        {
            if (!trial.Issued) return EmptyRead(trial.State);
            if (index+1>=limit || _details[index+1].Frame.Local==0) return EmptyRead(Near.Status.EndOfWindow);
            if (!_near[index+1].Captured) return EmptyRead(Near.Status.MissingReceipt);
            return Near.ReadNext(_details[index],_near[index].Input,trial,_details[index+1],_near[index+1].Input);
        }

        private static Near.Read EmptyRead(Near.Status state) =>
            new Near.Read { State=state, Min=float.NaN, Projected=float.NaN, Gap=float.NaN };

        private static void LawText(StringBuilder b,in Height.Law l)
        {
            if (!l.Valid) { b.Append("NA"); return; }
            b.Append(Number(l.Issued.x)).Append('|').Append(Number(l.Issued.y)).Append('|').Append(Number(l.Issued.z))
                .Append('|').Append(Number(l.Cap)).Append('|').Append(Number(l.Selected));
        }

        private static void TrialText(StringBuilder b,in Near.Trial t)
        {
            b.Append(t.State);
            if (t.Issued)
                b.Append('|').Append(Number(t.KneeY)).Append('|').Append(Number(t.FootY))
                    .Append('|').Append(Mm(t.End.LowerY)).Append('|').Append(Mm(t.End.FootY))
                    .Append('|').Append(Mm(t.Min)).Append('|').Append(Mm(t.Projected)).Append('|').Append(Mm(t.Gap));
        }

        private static void ReadText(StringBuilder b,in Near.Read r)
        {
            b.Append(r.State);
            if (float.IsFinite(r.Min))
                b.Append('|').Append(Mm(r.Min)).Append('|').Append(Mm(r.Projected)).Append('|').Append(Mm(r.Gap));
        }

        private void AppendNativeMotion(StringBuilder b,int origin,int index,in Step s,in Step next)
        {
            ref var sample=ref _near[index];
            ref var i=ref sample.Input;
            var p=sample.Parts;
            b.Append("\nRIGHT_NEAR_GROUND_PRE_V041930/origin-local-shared=").Append(origin).Append('|').Append(s.Frame.Local)
                .Append('|').Append(s.Frame.Step.Sequence).Append("/capture=").Append(sample.Captured ? i.State.ToString() : "MISSING");
            if (!sample.Captured) return;
            b.Append("/shin-footForecast=").Append(i.Shin).Append('|').Append(i.FootState)
                .Append("/pelvis-leftUpper-rightUpper-lower-foot=").Append(i.Hips.Parent).Append('|').Append(i.Hips.Left)
                .Append('|').Append(i.Upper).Append('|').Append(i.Lower).Append('|').Append(i.Foot)
                .Append("/leftLocal-body-loaded-normal-hipBounds=").Append(i.Right.Foot.Local).Append('|')
                .Append(i.Right.Foot.Body).Append('|').Append(i.Right.Loaded).Append('|').Append(i.Right.Normal).Append('|').Append(i.Hips.Bounded);
            if (!p.FootKnown) return;
            b.Append("/ankleXYZ-base-selected="); LawText(b,i.Ankle);
            b.Append("/nativeFree-min-pred-gapMm=").Append(Mm(i.FreeSole)).Append('|').Append(Mm(i.FreeProjected))
                .Append('|').Append(p.LowerKnown ? Mm(i.FreeDelta.magnitude) : "NA")
                .Append("/sole-coast-tether-rotationMm=").Append(Mm(p.FootCoast)).Append('|').Append(Mm(p.FootTether))
                .Append('|').Append(Mm(p.SoleRotation));
            if (p.LowerKnown)
            {
                b.Append("/kneeXYZ-base-selected="); LawText(b,i.Knee);
                b.Append("/lower-coast-common-spring-damper-parentFF-rotationMm=").Append(Mm(p.LowerCoast))
                    .Append('|').Append(Mm(p.LowerCommon)).Append('|').Append(Mm(p.LowerSpring)).Append('|').Append(Mm(p.LowerDamper))
                    .Append('|').Append(Mm(p.LowerFeedforward)).Append('|').Append(Mm(p.LowerRotation));
            }
            if (next.Frame.Local<=0 || s.Next!=next.Frame.Local || !next.Frame.Follows(s.Frame)) return;
            b.Append("/actualNext-local-min-pred-gapMm=").Append(next.Frame.Local).Append('|').Append(Mm(next.Min))
                .Append('|').Append(Mm(next.Pred)).Append('|').Append(Mm(next.Frame.Gap))
                .Append("/actualLowerRise-freeResidualMm=");
            if (!float.IsFinite(next.GapY) || !float.IsFinite(s.GapY) || !float.IsFinite(next.Frame.Ankle.y) ||
                !float.IsFinite(s.Frame.Ankle.y)) b.Append("NA");
            else
            {
                float rise=(next.Frame.Ankle.y-s.Frame.Ankle.y)-(next.GapY-s.GapY);
                float predicted=p.LowerCoast+p.LowerCommon+p.LowerSpring+p.LowerDamper+p.LowerFeedforward+p.LowerRotation;
                b.Append(Mm(rise)).Append('|').Append(p.LowerKnown ? Mm(rise-predicted) : "NA");
            }
            b.Append("/soleFreeResidualMm=").Append(Mm(next.Min-i.FreeSole))
                .Append("/nativeNonzero-signedNs=").Append(s.Nonzero).Append('|').Append(s.HasReading ? Number(s.Impulse) : "NA");
        }

        private static bool Changed(in Near.Trial trial) => trial.Issued && trial.End.Altered;
        private static bool BrokeNativeReady(in Near.Read read,in Step s) =>
            read.State==Near.Status.GeometryOutside && (Near.HasFirst(s) || Near.NewlyAdmitted(s));

        private void AppendNearGround(StringBuilder b)
        {
            int windows=0, positive=0, positiveTouched=0, positiveClear=0, conditionalWindows=0, newWindows=0, breaks=0;
            int intervened=0;
            for (int wIndex=0;wIndex<_count;wIndex++)
            {
                ref var w=ref _windows[wIndex];
                if (!MovingOrdinary(w)) continue;
                if (w.AnyRightWrite) { intervened++; continue; }
                windows++;
                int start=wIndex*DetailLimit, end=start+Math.Min(w.Seen,DetailLimit);
                int natural=0, conditional=0, unknownContacts=0, missing=0, firstPair=0, actions=0, broken=0;
                bool incomplete=false;
                for (int j=start;j<end;j++)
                {
                    ref var s=ref _details[j]; ref var sample=ref _near[j];
                    if (s.Frame.Local==0 || w.FirstFull>0 && s.Frame.Local>w.FirstFull) break;
                    Step next=j+1<end ? _details[j+1] : w.Boundary;
                    AppendNativeMotion(b,w.First.Local,j,s,next);
                    if (!sample.Captured || (!s.Full && sample.Input.State!=Height.Status.Captured)) missing++;
                    if (!sample.Captured || sample.Seed.State is Near.Status.Clock or Near.Status.Identity or Near.Status.MissingReceipt
                        or Near.Status.Law or Near.Status.Peer or Near.Status.Evidence or Near.Status.HipBudget or Near.Status.Footprint)
                        incomplete=true;
                    if (!sample.Captured || s.Full) continue;
                    var trial=sample.Seed;
                    bool firstNative=Near.HasFirst(s);
                    var first=Endpoint(j,end,trial);
                    var follow=default(Near.Trial);
                    var second=EmptyRead(Near.Status.NotExamined);
                    bool pair=firstNative && first.State==Near.Status.VerifiedGeometry;
                    if (!firstNative && first.State==Near.Status.VerifiedGeometry && j+1<end && _near[j+1].HasFollow)
                    {
                        follow=_near[j+1].Follow;
                        second=Endpoint(j+1,end,follow);
                        pair=second.State==Near.Status.VerifiedGeometry;
                    }
                    bool touched=Changed(trial) || Changed(follow);
                    if (pair && !touched)
                        pair=Near.NewlyAdmitted(_details[j+(firstNative ? 1 : 2)]);
                    if (touched) actions++;
                    if (Changed(trial) && BrokeNativeReady(first,next) ||
                        Changed(follow) && j+2<end && BrokeNativeReady(second,_details[j+2])) broken++;
                    if (pair)
                    {
                        if (touched) conditional++; else natural++;
                        int final=_details[j+(firstNative ? 1 : 2)].Frame.Local;
                        if (firstPair==0 || final<firstPair) firstPair=final;
                    }
                    if (first.State==Near.Status.ContactUnknown || second.State==Near.Status.ContactUnknown) unknownContacts++;
                    b.Append("\nRIGHT_NEAR_GROUND_PAIR_V041930/origin-local=").Append(w.First.Local).Append('|').Append(s.Frame.Local)
                        .Append("/nativeReadyAtStart=").Append(firstNative).Append("/seed="); TrialText(b,trial);
                    b.Append("/next="); ReadText(b,first); b.Append("/follow="); TrialText(b,follow);
                    b.Append("/second="); ReadText(b,second);
                    b.Append("/twoPRE=").Append(pair ? touched ? "CONDITIONAL" : "NATIVE" : "UNPROVEN");
                }
                bool tailOmitted=w.Seen>DetailLimit && (w.FirstFull==0 || w.FirstFull>_details[end-1].Frame.Local);
                string control="NO_NATIVE_LOAD";
                if (w.Joined>0)
                {
                    positive++;
                    if (actions>0) { positiveTouched++; control="TOUCHED"; }
                    else if (natural>0 && missing==0 && !incomplete && !tailOmitted)
                    { positiveClear++; control="REVIEWED_UNCHANGED"; }
                    else control="INCOMPLETE";
                }
                if (conditional>0) { conditionalWindows++; if (w.Joined==0) newWindows++; }
                breaks+=broken;
                b.Append("\nRIGHT_NEAR_GROUND_WINDOW_V041930/origin=").Append(w.First.Local)
                    .Append("/nativeFirstJoined-count-Ns=").Append(w.FirstJoined).Append('|').Append(w.Joined).Append('|').Append(Number(w.JoinedImpulse))
                    .Append("/firstPairEnd-nativePairs-conditionalPairs=").Append(firstPair).Append('|').Append(natural).Append('|').Append(conditional)
                    .Append("/changedSeeds-nativeReadyLosses-contactCuts-missingCommands=").Append(actions).Append('|').Append(broken)
                    .Append('|').Append(unknownContacts).Append('|').Append(missing)
                    .Append("/positiveControl=").Append(control).Append("/prefixOmittedBeforeFull=").Append(tailOmitted);
            }
            b.Append("\nRIGHT_NEAR_GROUND_SUMMARY_V041930/movingOrdinary-nativePositive-positiveTouched=").Append(windows)
                .Append('|').Append(positive).Append('|').Append(positiveTouched)
                .Append("/positiveReviewedUnchanged-incomplete=").Append(positiveClear).Append('|').Append(positive-positiveTouched-positiveClear)
                .Append("/conditionalWindows-ofWhichNativeUnloaded-nativeReadyLosses-faults=").Append(conditionalWindows)
                .Append('|').Append(newWindows).Append('|').Append(breaks).Append('|').Append(_nearFaults)
                .Append("/model=CONDITIONED_NATIVE_XZ_ANGULAR_AND_ZERO_CONTACT/noLoadCredit=True/maxOffsetMm=3").Append("/excludedPhysicalWindows=").Append(intervened);
        }
    }
}
