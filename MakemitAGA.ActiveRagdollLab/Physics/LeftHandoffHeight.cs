using System;
using System.Globalization;
using System.Text;
using UnityEngine;
using Command = MakemitAGA.ActiveRagdollLab.Model.HipAnchorPairReport.Command;
using Row = MakemitAGA.ActiveRagdollLab.Physics.LeftHandoffAudit.Row;
using Phase = MakemitAGA.ActiveRagdollLab.Physics.LeftHandoffAudit.Phase;

namespace MakemitAGA.ActiveRagdollLab.Physics
{
    // Counterfactual child-only normal commands. Mita's source, both hips, right
    // leg and angular writes are conditioned on their actual receipts. No solver
    // callback, impulse, friction or serial load can be manufactured by this model.
    internal static class LeftHandoffHeight
    {
        internal const float GuardGap = .00475f, GuardLow = -.00175f;
        private const float Top = StanceLoadAdmission.MaxGapMeters;
        internal enum Status { MissingReceipt, Captured, Endpoint, LeftFrame, FivePoints, FootMotion, ParentTransport, ShinMotion, Pulse, CaptureFault,
            Clock, Stale, Floor, NativeLoad, HipPair, HipBudget, Peer, PeerSupport, LegIdentity, Law, Reserve, HardGap,
            ContactUnknown, NoOrdinary, Censored, Complete }

        internal struct Law
        {
            internal Vector3 Raw, Issued;
            internal float Cap, Selected, Kp, Kd, Drag, Hard;
            internal bool Valid => HipPointPairMobility.V(Raw) && HipPointPairMobility.V(Issued) &&
                float.IsFinite(Cap) && float.IsFinite(Selected) && Cap > 0f && Selected >= Cap &&
                float.IsFinite(Kp) && Kp > 0f && float.IsFinite(Kd) && Kd >= 0f &&
                float.IsFinite(Drag) && Drag >= 0f && float.IsFinite(Hard) && Hard > GuardGap &&
                RightThighTracking.Same(Vector3.ClampMagnitude(Raw,Selected),Issued);
            internal bool InBase => Issued.magnitude <= Cap + .00001f;
            internal float LimitY => Mathf.Sqrt(Mathf.Max(0f, Cap*Cap - Issued.x*Issued.x - Issued.z*Issued.z));
        }

        internal struct Hip
        {
            internal bool Known;
            internal int Parent, Left, Right;
            internal float LeftN, RightN, LeftRatio, RightRatio, LeftGap, RightGap;
            private static float Ratio(in Command c)
            {
                float m=0f;
                void Include(float v) { m = float.IsFinite(v) && v>=0f ? MathF.Max(m,v) : float.NaN; }
                Include(c.PointBudgetRatio); Include(c.UpperCorrectionBudgetRatio); Include(c.UpperActuatorBudgetRatio);
                Include(c.ReceiverBudgetRatio); Include(c.CommonBudgetRatio);
                return m;
            }
            internal static Hip Pair(in Command l, in Command r, in Runtime.PhysicsStepContext step, int left, int right)
            {
                if (!l.JointSolved || !r.JointSolved || !l.Step.Matches(step) || !r.Step.Matches(step) ||
                    l.Fixed != left || r.Fixed != right || l.ChildId == 0 || r.ChildId == 0 || l.ChildId == r.ChildId ||
                    l.ParentId == 0 || l.ParentId != r.ParentId || l.ParentId == l.ChildId || l.ParentId == r.ChildId ||
                    !RightThighTracking.Same(l.Force,r.PeerForce) || !RightThighTracking.Same(r.Force,l.PeerForce)) return default;
                return new Hip { Known=true, Parent=l.ParentId, Left=l.ChildId, Right=r.ChildId,
                    LeftN=l.Force.magnitude, RightN=r.Force.magnitude, LeftRatio=Ratio(l), RightRatio=Ratio(r),
                    LeftGap=l.Error.magnitude, RightGap=r.Error.magnitude };
            }
            internal bool Bounded => Known && float.IsFinite(LeftN) && float.IsFinite(RightN) &&
                LeftRatio >= 0f && LeftRatio <= 1.0001f && RightRatio >= 0f && RightRatio <= 1.0001f &&
                LeftGap >= 0f && LeftGap < FootContactGeometryLimits.AnchorValidityMeters &&
                RightGap >= 0f && RightGap < FootContactGeometryLimits.AnchorValidityMeters;
        }

        internal struct Peer
        {
            internal LandingPulseWindow.Foot Foot;
            internal bool Loaded, Geometry, Inside, Normal;
            internal float Min, Gap;
        }

        internal struct Input
        {
            internal Status State;
            internal LeftShinForecast.Status Shin;
            internal RightFootLandingForecast.Status FootState;
            internal Runtime.PhysicsStepContext Step;
            internal Runtime.SourceStepContext Source;
            internal int Local, Upper, Lower, Foot;
            internal Hip Hips;
            internal Peer Right;
            internal Law Knee, Ankle;
            internal Vector3 KneeGap, FreeKnee, FreeDelta;
            internal float FreeSole, FreeProjected;
            internal FootBoxGeometry.PlanarFootprint FreeFootprint;
        }

        // The native admission predictor advects every corner at its own point
        // velocity for one current fixed interval. Its minimum may change corners.
        internal static float Projected(in RightKneePivot.Frame box, in RightFootLandingForecast.Result foot, Vector3 velocity)
        {
            float min=float.PositiveInfinity;
            for(int x=-1;x<=1;x+=2)
                for(int y=-1;y<=1;y+=2)
                    for(int z=-1;z<=1;z+=2)
                    {
                        var p=foot.Foot+foot.R*(box.Center+new Vector3(x*box.Half.x,y*box.Half.y,z*box.Half.z));
                        float vy=velocity.y+Vector3.Cross(foot.W,p-foot.Com).y;
                        min=Mathf.Min(min,p.y-(box.FloorCenter.y+box.FloorHalf.y)+vy*box.Dt);
                    }
            return min;
        }

        internal static Status Check(in Row r,bool command,bool allowLoadedEndpoint=false)
        {
            if (!r.Frame.ClockValid || !(r.Frame.Step.Dt>0f && r.Frame.Step.Dt<=.1f)) return Status.Clock;
            if (!float.IsFinite(r.Frame.Age) || r.Frame.Age<0f || r.Frame.Age>StanceLoadAdmission.MaxAgeSeconds) return Status.Stale;
            // H+2 may schedule its first native load after its PRE pose has been measured.
            bool loadedEndpoint=allowLoadedEndpoint && !command && r.Phase==Phase.Formal && r.HasLiveLoad &&
                r.LiveLoaded && r.GateEligible && r.Loads==LeftHandoffAudit.Load.Full;
            if (!loadedEndpoint && (r.Loads!=LeftHandoffAudit.Load.Collider || r.LiveLoaded || r.GateEligible)) return Status.NativeLoad;
            if (!r.Predicted || !r.Measured || !r.Inside || !r.KnownGap || !float.IsFinite(r.Min) || !float.IsFinite(r.Pred) ||
                r.Authorized==0 || r.Authorized!=r.Frame.Floor) return Status.Floor;
            var i=r.Height;
            if (i.State!=Status.Captured && (command || i.State!=Status.Endpoint)) return i.State==Status.Endpoint ? Status.MissingReceipt : i.State;
            if (!i.Step.Matches(r.Frame.Step) || !i.Source.Matches(r.Frame.Source) || i.Local!=r.Frame.Local) return Status.Clock;
            var peer=i.Right.Foot;
            if (!peer.Valid || !peer.Step.Matches(r.Frame.Step) || !peer.Source.Matches(r.Frame.Source) ||
                peer.Root!=r.Frame.Root || peer.Floor!=r.Frame.Floor || peer.Body==r.Frame.Body) return Status.Peer;
            if (i.Right.Loaded && (!peer.Active || !i.Right.Geometry || !i.Right.Inside || !i.Right.Normal ||
                !float.IsFinite(i.Right.Min) || !float.IsFinite(i.Right.Gap) || i.Right.Gap<0f || i.Right.Gap>=FootContactGeometryLimits.AnchorValidityMeters)) return Status.PeerSupport;
            if (!i.Hips.Known || i.Hips.Left!=i.Upper) return Status.HipPair;
            if (!i.Hips.Bounded) return Status.HipBudget;
            if (i.Foot!=r.Frame.Body || i.Lower==0 || i.Upper==i.Lower || i.Lower==i.Foot || i.Upper==i.Foot) return Status.LegIdentity;
            if (!HipPointPairMobility.V(r.Delta) || !HipPointPairMobility.V(i.KneeGap)) return Status.Law;
            if (!command) return Status.Captured;
            if (!i.Knee.Valid || !i.Ankle.Valid ||
                !HipPointPairMobility.V(i.FreeKnee) || !HipPointPairMobility.V(i.FreeDelta) ||
                !float.IsFinite(i.FreeSole) || !float.IsFinite(i.FreeProjected)) return Status.Law;
            if (!i.Knee.InBase || !i.Ankle.InBase) return Status.Reserve;
            return Status.Captured;
        }

        internal struct Offset
        {
            internal float Y,V;
            internal Offset Advance(float deltaA, float dt, float damping)
            {
                float v=(V+deltaA*dt)*damping;
                return new Offset { V=v, Y=Y+v*dt };
            }
        }
        internal struct Trial
        {
            internal Offset Lower, Foot;
            internal float KneeY, FootY, CancelParent, PreviousLowerDeltaV;
            internal bool BandOverlap, FootLimited, KneeLimited;
            internal float FreeNextMin, FreeNextPred;
        }
        private static float Horizontal2(Vector3 a) => a.x*a.x+a.z*a.z;
        private static float RadiusY(float radius,Vector3 a) => Mathf.Sqrt(Mathf.Max(0f,radius*radius-Horizontal2(a)));
        private static float Length(Vector3 a,float dy) => Mathf.Sqrt(Horizontal2(a)+(a.y+dy)*(a.y+dy));

        // Every input to this command exists at PRE_N, after the bilateral commit.
        // The separate readback below is the first operation allowed to use PRE_N+1.
        internal static Status Issue(in Row r, in Trial before, out Trial trial)
        {
            trial=default;
            var status=Check(r,true);
            if (status!=Status.Captured) return status;
            var i=r.Height; float dt=r.Frame.Step.Dt;
            var k=i.Knee; var a=i.Ankle;
            if (Length(i.KneeGap,before.Lower.Y)>=k.Hard || Length(r.Delta,before.Foot.Y-before.Lower.Y)>=a.Hard)
                return Status.HardGap;
            float kd=Mathf.Max(0f,1f-k.Drag*dt), ad=Mathf.Max(0f,1f-a.Drag*dt);
            float kr=kd*dt*dt, ar=ad*dt*dt;
            if (!(kr>0f && ar>0f)) return Status.Law;
            bool retained=r.Phase==Phase.Retained;
            var fc=before.Foot.Advance(0f,dt,ad);
            // Compensate the changed Lower point in the existing parent P/D/FF
            // reference. This keeps the native Foot command during retained contact.
            trial.CancelParent=a.Kp*before.Lower.Y+a.Kd*before.Lower.V+before.PreviousLowerDeltaV/dt;
            float ay=a.Issued.y-a.Kp*before.Foot.Y-a.Kd*before.Foot.V;
            trial.BandOverlap=true;
            if (!retained)
            {
                float s=i.FreeSole+fc.Y, p=i.FreeProjected+fc.Y+fc.V*dt;
                const float aimLow=.0001f, aimHigh=Top-.0001f;
                float lo=Mathf.Max((aimLow-s)/ar,(aimLow-p)/(2f*ar)), hi=Mathf.Min((aimHigh-s)/ar,(aimHigh-p)/(2f*ar));
                trial.BandOverlap=lo<=hi;
                float relative=ay-a.Issued.y;
                ay=a.Issued.y+(trial.BandOverlap ? Mathf.Clamp(relative,lo,hi) : lo);
            }
            trial.FootY=Mathf.Clamp(ay,-a.LimitY,a.LimitY);
            // Identical native command must remain bit-exact on the planted shoe
            // (including at the spherical budget boundary).
            if (retained) trial.FootY=a.Issued.y;
            trial.FootLimited=MathF.Abs(trial.FootY-ay)>.0001f;
            trial.Foot=before.Foot.Advance(trial.FootY-a.Issued.y,dt,ad);

            trial.FreeNextMin=i.FreeSole+trial.Foot.Y;
            trial.FreeNextPred=i.FreeProjected+trial.Foot.Y+trial.Foot.V*dt;
            var lc=before.Lower.Advance(0f,dt,kd);
            // During contact use the predicted ankle-to-sole lever on the fixed
            // plane as a Lower target. Only the Lower actuator can prepare it.
            float target=i.FreeDelta.y+(retained ? -i.FreeSole : trial.Foot.Y);
            float ky=k.Issued.y+Mathf.Max(-k.Kp*before.Lower.Y-k.Kd*before.Lower.V,
                (target-RadiusY(GuardGap,i.FreeDelta)-lc.Y)/kr);
            float kneeLimit=k.Hard-.000001f;
            if (Horizontal2(i.FreeKnee)>=kneeLimit*kneeLimit) return Status.HardGap;
            float room=RadiusY(kneeLimit,i.FreeKnee);
            float loK=Mathf.Max(-k.LimitY,k.Issued.y+(-room-i.FreeKnee.y-lc.Y)/kr);
            float hiK=Mathf.Min(k.LimitY,k.Issued.y+(room-i.FreeKnee.y-lc.Y)/kr);
            if (loK>hiK) return Status.HardGap;
            trial.KneeY=Mathf.Clamp(ky,loK,hiK);
            trial.KneeLimited=MathF.Abs(trial.KneeY-ky)>.0001f;
            trial.Lower=before.Lower.Advance(trial.KneeY-k.Issued.y,dt,kd);
            trial.PreviousLowerDeltaV=trial.Lower.V-before.Lower.V;
            if (!float.IsFinite(trial.CancelParent) || !float.IsFinite(trial.Foot.Y) || !float.IsFinite(trial.Lower.Y)) return Status.Law;
            if (Length(i.FreeKnee,trial.Lower.Y)>=k.Hard ||
                Length(i.FreeDelta,(retained ? -i.FreeSole : trial.Foot.Y)-trial.Lower.Y)>=a.Hard) return Status.HardGap;
            return Status.Captured;
        }

        internal struct Read
        {
            internal float Min, Pred, Gap, Knee;
            internal bool Eligible, Guard, Clear;
        }
        internal static Status ReadNext(in Row from, in Row to, in Trial trial, out Read read)
        {
            read=default;
            if (!to.Frame.Follows(from.Frame) || from.Next!=to.Frame.Local || from.Origin!=to.Origin) return Status.Clock;
            var status=Check(to,false);
            if (status!=Status.Captured) return status;
            var old=from.Height; var next=to.Height;
            if (next.Lower!=old.Lower || next.Hips.Left!=old.Hips.Left || next.Hips.Right!=old.Hips.Right ||
                next.Hips.Parent!=old.Hips.Parent) return Status.LegIdentity;
            if (!next.Right.Foot.Follows(old.Right.Foot)) return Status.Peer;
            if (old.Right.Loaded && (!next.Right.Loaded ||
                (next.Right.Min>Top && next.Right.Min-old.Right.Min>Top))) return Status.PeerSupport;
            // A different normal Foot write cannot reuse a measured contact response.
            // A zero callback is only permission to compare the unloaded trajectory.
            if (from.Phase!=Phase.Retained && (!from.Hit || from.Nonzero!=0 || from.Unread!=0 || from.Exit!=0))
                return Status.ContactUnknown;
            read.Min=to.Min+trial.Foot.Y;
            read.Pred=to.Pred+trial.Foot.Y+trial.Foot.V*to.Frame.Step.Dt;
            read.Gap=Length(to.Delta,trial.Foot.Y-trial.Lower.Y);
            read.Knee=Length(next.KneeGap,trial.Lower.Y);
            if (!float.IsFinite(read.Min) || !float.IsFinite(read.Pred) || !float.IsFinite(read.Knee) || !float.IsFinite(read.Gap)) return Status.Law;
            if (read.Gap>=old.Ankle.Hard || read.Knee>=old.Knee.Hard) return Status.HardGap;
            read.Eligible=to.Phase==Phase.Formal && to.Formal && to.Base=="READY" && to.Geometry=="GATE" &&
                to.Gate!=null && to.Frame.CurrentGait && to.Strong && to.Gait.Hits==5 && to.Gait.Same && to.Gait.Surface==to.Frame.Floor;
            read.Guard=read.Eligible && read.Min>=GuardLow && read.Pred>=GuardLow && read.Min<=Top && read.Pred<=Top && read.Gap<=GuardGap;
            read.Clear=read.Guard && read.Min>=0f && read.Pred>=0f && trial.FreeNextMin>=0f &&
                trial.FreeNextPred>=0f && trial.FreeNextMin<=Top && trial.FreeNextPred<=Top;
            return Status.Captured;
        }

        private static string N(float x) => float.IsFinite(x) ? x.ToString("G7",CultureInfo.InvariantCulture) : "NA";
        private static string Mm(float x) => N(x*1000f);
        internal static void AppendEnvironment(StringBuilder b,in Input i)
        {
            b.Append("/receipt=").Append(i.State);
            if (i.State==Status.ShinMotion) b.Append('-').Append(i.Shin);
            if (i.State==Status.FootMotion) b.Append('-').Append(i.FootState);
            var p=i.Right; var f=p.Foot;
            b.Append("/rightLocal-body-floor-formal-pre-load-normal-minMm-gapMm=");
            if (f.Valid) b.Append(f.Local).Append('|').Append(f.Body).Append('|').Append(f.Floor).Append('|')
                .Append(f.Active).Append('|').Append(f.Precontact).Append('|').Append(p.Loaded).Append('|').Append(p.Normal).Append('|')
                .Append(p.Geometry ? Mm(p.Min) : "NA").Append('|').Append(p.Geometry ? Mm(p.Gap) : "NA");
            else b.Append("NA");
            var h=i.Hips;
            b.Append("/pelvis-leftUpper-rightUpper-leftN-rightN-leftRatio-rightRatio-leftGapMm-rightGapMm=");
            if (h.Known) b.Append(h.Parent).Append('|').Append(h.Left).Append('|').Append(h.Right).Append('|')
                .Append(N(h.LeftN)).Append('|').Append(N(h.RightN)).Append('|').Append(N(h.LeftRatio)).Append('|').Append(N(h.RightRatio))
                .Append('|').Append(Mm(h.LeftGap)).Append('|').Append(Mm(h.RightGap));
            else b.Append("NA");
            if (i.State!=Status.Captured) return;
            b.Append("/kneeRawY-issuedY-limitY-baseCap=").Append(N(i.Knee.Raw.y)).Append('|').Append(N(i.Knee.Issued.y))
                .Append('|').Append(N(i.Knee.LimitY)).Append('|').Append(N(i.Knee.Cap));
            b.Append("/ankleRawY-issuedY-limitY-baseCap-selectedCap=").Append(N(i.Ankle.Raw.y)).Append('|').Append(N(i.Ankle.Issued.y))
                .Append('|').Append(N(i.Ankle.LimitY)).Append('|').Append(N(i.Ankle.Cap)).Append('|').Append(N(i.Ankle.Selected));
        }

        internal struct Outcome
        {
            internal bool Ordinary, Complete, BasePair, GuardPair, ClearPair;
        }

        internal static Outcome AppendWindow(StringBuilder b,int origin,Row[] rows,int count,string end,
            int omitted=0,int nativeOrdinary=0,Row boundary=default)
        {
            int handoff=-1, eligible=0, guarded=0, clear=0, issued=0, stopped=0;
            var status=Status.Captured;
            Trial previous=default;
            for(int j=0;j<count;j++)
            {
                ref var row=ref rows[j];
                if (row.Phase==Phase.Ordinary && handoff<0) handoff=j;
                if (row.Phase!=Phase.Retained && row.Phase!=Phase.Ordinary && (handoff<0 || row.Phase!=Phase.Formal)) break;
                if (handoff>=0 && j>handoff+2) break;
                b.Append("\nLEFT_HANDOFF_HEIGHT_STEP_V041870/origin=").Append(origin).Append("/local=").Append(row.Frame.Local);
                AppendEnvironment(b,row.Height);
                if (j>0 && status==Status.Captured)
                {
                    status=ReadNext(rows[j-1],row,previous,out var read);
                    if (status==Status.Captured)
                    {
                        b.Append("/nativeMin-pred-gapMm=").Append(Mm(row.Min)).Append('|').Append(Mm(row.Pred)).Append('|').Append(Mm(row.Delta.magnitude))
                            .Append("/trialMin-pred-gap-kneeMm=").Append(Mm(read.Min)).Append('|').Append(Mm(read.Pred)).Append('|').Append(Mm(read.Gap)).Append('|').Append(Mm(read.Knee));
                        if (handoff>=0 && j>handoff)
                        {
                            if (read.Eligible) eligible++;
                            if (read.Guard) guarded++;
                            if (read.Clear) clear++;
                        }
                    }
                }
                if (status==Status.Captured && (handoff<0 || j<handoff+2))
                {
                    status=Issue(row,previous,out var result);
                    if (status==Status.Captured)
                    {
                        previous=result; issued++;
                        b.Append("/kneeY-footY-parentCompA=").Append(N(result.KneeY)).Append('|').Append(N(result.FootY)).Append('|').Append(N(result.CancelParent))
                            .Append("/lower-footDyMm-lower-footDv=").Append(Mm(result.Lower.Y)).Append('|').Append(Mm(result.Foot.Y)).Append('|')
                            .Append(N(result.Lower.V)).Append('|').Append(N(result.Foot.V))
                            .Append("/freeTrialMin-predMm=").Append(Mm(result.FreeNextMin)).Append('|').Append(Mm(result.FreeNextPred))
                            .Append("/bandOverlap-kneeLimited-footLimited=").Append(result.BandOverlap).Append('|').Append(result.KneeLimited).Append('|').Append(result.FootLimited);
                    }
                }
                else if (status==Status.Captured) status=Status.Complete;
                if (status!=Status.Captured && status!=Status.Complete && stopped==0) stopped=row.Frame.Local;
                b.Append("/trajectory=").Append(status);
            }
            int handoffLocal=handoff>=0 ? rows[handoff].Frame.Local : nativeOrdinary;
            if (status==Status.Captured)
            {
                status=Status.Censored;
                if (handoffLocal==0 && omitted==0 && end=="RELEASE")
                    status=boundary.Phase==Phase.Boundary && boundary.Frame.Age>StanceLoadAdmission.MaxAgeSeconds ? Status.Stale : Status.NoOrdinary;
            }
            var outcome=new Outcome { Ordinary=handoffLocal>0, Complete=status==Status.Complete, BasePair=eligible==2,
                GuardPair=status==Status.Complete && guarded==2, ClearPair=status==Status.Complete && clear==2 };
            b.Append("\nLEFT_HANDOFF_HEIGHT_V041870/origin=").Append(origin).Append("/handoff=").Append(handoffLocal==0 ? "NA" : handoffLocal.ToString(CultureInfo.InvariantCulture))
                .Append("/issued-firstCut=").Append(issued).Append('|').Append(stopped==0 ? "NA" : stopped.ToString(CultureInfo.InvariantCulture))
                .Append("/end=").Append(status).Append("/eligible-guarded-nonpenetrating=").Append(eligible).Append('|').Append(guarded).Append('|').Append(clear)
                .Append("/pairGuard-pairClear=").Append(outcome.GuardPair).Append('|').Append(outcome.ClearPair)
                .Append("/scope=CONDITIONAL_H_PLUS_1_2");
            return outcome;
        }
    }
}
