using System;
using System.Text;
using UnityEngine;
using Tick = MakemitAGA.ActiveRagdollLab.Physics.BilateralFootTransitionTrace.Tick;
using Receipt = MakemitAGA.ActiveRagdollLab.Physics.RightReleaseIssuedSequence.Receipt;
using Seq = MakemitAGA.ActiveRagdollLab.Physics.RightReleaseIssuedSequence;
using Phase = MakemitAGA.ActiveRagdollLab.Physics.FootLandingOpportunityAudit.Phase;
using Trigger = MakemitAGA.ActiveRagdollLab.Physics.FootGaitEvidence.Trigger;

namespace MakemitAGA.ActiveRagdollLab.Physics
{
    // One prospective swing edge, followed through its first strong bout. Only free-shoe
    // translation changes. The physical shin, rotations, floor identity and gait remain measured.
    // Keep small numeric receipts, then evaluate both trajectories when producing the report.
    internal sealed partial class RightPreLatchReplay
    {
        internal const int MaxEndpoints = 12;
        // An entry at the end of the search still has two distinct subsequent receipts.
        private const int Following = StanceLoadAdmission.ReadySamples;
        private readonly Sample[] _rows = new Sample[MaxEndpoints+1+Following];
        private LeftReleaseContact.Frame _ordinary;
        private RightFootLandingForecast.Result _previousForecast;
        private bool _hasForecast;
        private Vector3 _estimatedLower;
        private int _count, _strong, _miss, _latch, _upper, _parent;
        private string _end;
        private int _endLocal;
        internal int Seed { get; }
        internal bool Open => _end==null;

        internal static bool Signal(in Tick previous,in Tick t,Receipt f,bool free)
        {
            if (!free || previous.Active || previous.Precontact || !previous.DescentShoe.Free ||
                previous.Motion!="STEADY" || t.Motion!="STEADY" || previous.Phase!=Phase.Swing || t.Phase!=Phase.Swing ||
                (previous.Gait.Swing & Trigger.Tangential)==0 || t.Gait.Swing!=Trigger.None ||
                t.RightOpenDepth!=0 || t.Miss || t.PendingMiss || !OrdinaryFootEntry.TooDeep(t.BoxMin) ||
                !t.Full || !t.QualifiedIdentity || !t.RightIdentity.Qualified || t.RightIdentity.Collider!=t.Floor ||
                !(t.Age>=0f && t.Age<=StanceLoadAdmission.MaxAgeSeconds) ||
                (t.Foot-t.Lower).magnitude>RightReleaseDescent.Radius ||
                f?.Predicted!=true || !f.Geometry || !f.Matches(t) || !(f.Issued.Box<t.BoxMin)) return false;
            return previous.DescentShoe.LowerBody==f.Lower && BilateralFootTransitionTrace.Next(previous,t) &&
                Seq.SameProbes(t,Seq.Five(f.Pose.Box,t.Foot,f.Pose.Box.FootR,f.Up));
        }

        // Each entry is PRE_N geometry plus the native command actually issued FOR_N.
        // EndpointError compares the PRE with the prior (unmodified) native forecast.
        private struct Sample
        {
            internal int Local;
            internal float Min, Forecast, Dt, EndpointError, LowerError;
            internal float? Knee;
            internal bool Strong, HasEntry, Surface, HasLaw, Free, LoadStance;
            internal Vector3 Gap, ForecastGap, Up, Com, Velocity, Angular;
            internal RightKneePivot.Frame Box;
            internal LandingFootTraction.Input Law;
            internal OrdinaryFootEntry.Sample Entry;
        }

        internal RightPreLatchReplay(int seed) { Seed=seed; }

        internal void Read(in Tick previous,in Tick t,Receipt f,bool free)
        {
            if (!Open) return;
            bool ordinary=t.Active && !t.Was && t.Ordinary && !t.Precontact && t.EventFloor==t.Floor;
            bool strong=Seq.Strong(t);
            bool adjacent=t.Local==Seed+_count && BilateralFootTransitionTrace.Next(previous,t) &&
                previous.DescentShoe.LowerBody==t.DescentShoe.LowerBody && previous.Step.Dt>0f;
            string boundary=null;
            if (!adjacent) boundary="Discontinuity";
            else if (t.Motion!="STEADY") boundary="MotionChanged";
            else if (!free && !ordinary) boundary="OwnershipChanged";
            else if (t.Gait.Swing!=Trigger.None || t.Phase is Phase.Lift or Phase.Unknown || (_strong!=0 && !strong)) boundary="BoutEnded";
            else if (t.RightOpenDepth>0 && t.RightOpenDepth<=Seed) boundary="PreexistingDepthLatch";
            else if (f?.Geometry!=true || !f.Matches(t)) boundary="MissingPose";
            if (boundary!=null) { Finish(t.Local,boundary); return; }
            var box=f.Pose.Box;
            bool surface=t.Full && t.QualifiedIdentity && t.RightIdentity.Qualified && t.RightIdentity.Collider==t.Floor &&
                t.Age>=0f && t.Age<=StanceLoadAdmission.MaxAgeSeconds &&
                Seq.SameProbes(t,Seq.Five(box,t.Foot,box.FootR,f.Up));
            if (ordinary)
                _ordinary=new LeftReleaseContact.Frame { Step=t.Step,Source=t.Source.Clock,Local=t.Local,Root=t.Source.Root,Body=t.Body,Floor=t.Floor };
            var h=t.ChainHeight;
            float? knee=null;
            if (h.MeasuredKneeDistanceSquared.HasValue && h.Epoch==t.Step.Epoch && h.Shared==t.Step.Sequence &&
                h.Source==t.Source.Clock.Sequence && h.Root==t.Source.Root && h.Body==t.Body && h.Floor==t.Floor &&
                h.Lower==f.Lower && h.Upper!=0 && h.Parent!=0)
            {
                if (_upper!=0 && (h.Upper!=_upper || h.Parent!=_parent)) { Finish(t.Local,"LegChanged"); return; }
                _upper=h.Upper; _parent=h.Parent; knee=MathF.Sqrt(h.MeasuredKneeDistanceSquared.Value);
            }
            float residual=_hasForecast ? MathF.Max(MathF.Abs(t.BoxMin-_previousForecast.Box),
                RightReleaseShoeRotation.NativeCornerError(_previousForecast,f)) : float.NaN;
            // Shin motion is constrained upstream. Keep this causal trend separate from
            // the measured leg used to close the previous solve, including held render frames.
            float lowerError=_hasForecast ? (_estimatedLower-t.Lower).magnitude : float.NaN;
            _estimatedLower=t.Lower+(t.Lower-previous.Lower)*(t.Step.Dt/previous.Step.Dt);
            var law=new LandingFootTraction.Input(f.Motion);
            _rows[_count++]=new Sample { Local=t.Local, Min=t.BoxMin, Forecast=f.Predicted?f.Issued.Box:float.NaN,
                Dt=t.Step.Dt, EndpointError=residual, LowerError=lowerError, Knee=knee, Gap=t.Foot-t.Lower,
                ForecastGap=f.Issued.Foot-_estimatedLower, Box=box, Up=f.Up,
                Free=free, LoadStance=strong && t.Phase==Phase.Stance && RightPostPrecontactReplay.SourceSpeed(t),
                Com=f.Pose.Com, Velocity=f.Pose.Velocity, Angular=f.Pose.W,
                HasEntry=RightPostPrecontactReplay.HasEntry(t), Entry=t.Entry, Strong=strong, Surface=surface,
                HasLaw=free && f.Predicted && law.Tether.IssuedLocal==t.Local && law.Valid &&
                    MathF.Abs(law.Tether.BaselineAppliedY-law.Applied.y)<=.0001f, Law=law };
            if (strong && _strong==0) _strong=t.Local;
            if (t.RightOpenDepth>0 && _latch==0) _latch=t.RightOpenDepth;
            if (t.Miss && _miss==0) _miss=t.Local;
            _hasForecast=free && f.Predicted;
            _previousForecast=f.Issued;
            if (ordinary) Finish(t.Local,"NativeOrdinary");
            else if (!surface) Finish(t.Local,"IdentityOrSourceLost");
            else if (_count==_rows.Length) Finish(t.Local,"EvidenceLimit");
        }

        internal void Finish(int local,string reason)
        {
            if (!Open) return;
            _end=reason; _endLocal=local;
        }

        // Net world Y is requested from the information at the current PRE. The next
        // measured shin position is used only when checking the resulting endpoint.
        private static string Advance(in Sample s,bool prepare,ref float position,ref float velocity,
            out float commandY,out float extraY)
        {
            commandY=extraY=float.NaN;
            if (!s.HasLaw || !(s.Dt>0f && s.Dt<=StanceLoadAdmission.MaxAgeSeconds)) return "MissingCommand";
            var law=s.Law;
            float damping=MathF.Max(0f,1f-law.Drag*s.Dt);
            float response=damping*s.Dt*s.Dt;
            if (!(response>0f) || !float.IsFinite(s.Forecast)) return "InvalidForecast";
            var adjusted=law.Tether.Raw;
            adjusted.y-=law.Tether.Kp*position+law.Tether.Kd*velocity;
            // When ordinary feedback exceeds its base budget a different state could
            // select a different reserve or change XZ. This vertical-only model ends here.
            if (law.Tether.Raw.magnitude>law.Cap || adjusted.magnitude>law.Cap) return "FeedbackBudget";
            float baseVelocity=(velocity+(adjusted.y-law.Applied.y)*s.Dt)*damping;
            float freeHeight=s.Forecast+position+baseVelocity*s.Dt;
            extraY=prepare ? MathF.Max(0f,(RightReleaseDescent.Low-freeHeight)/response) : 0f;
            adjusted.y+=extraY;
            if (!HipPointPairMobility.V(adjusted) || adjusted.magnitude>law.Cap) return "CommandBudget";
            commandY=adjusted.y;
            velocity=baseVelocity+extraY*s.Dt*damping;
            position+=velocity*s.Dt;
            return float.IsFinite(position) && float.IsFinite(velocity) ? null : "InvalidTranslation";
        }

        private static string CheckGeometry(in Sample s,float position,out float bottom,out float gap)
        {
            bottom=s.Min+position;
            gap=(s.Gap+Vector3.up*position).magnitude;
            if (!s.Surface || !float.IsFinite(bottom) || !float.IsFinite(gap)) return "MissingGeometry";
            if (gap>RightReleaseDescent.Radius) return "AnkleGap";
            var box=s.Box;
            var foot=box.FootAnkle+Vector3.up*position;
            var probes=Seq.Five(box,foot,box.FootR,s.Up);
            if (!probes.WithinIdentity || MathF.Abs(probes.Center)+probes.Spread*.5f>FootGroundIdentityReading.MaxCenter ||
                !FootBoxGeometry.Inside(foot,box.FootR,box.Center,box.Half,box.FloorCenter,box.FloorHalf)) return "FivePointGeometry";
            if (s.Knee.HasValue && !(s.Knee.Value>=0f && s.Knee.Value<KneeCharacterJointResponseIsolation.TetherAnchorValidityMeters))
                return "KneeGap";
            return null;
        }

        private void AppendLane(StringBuilder b,int origin,int pulses,RightFormalLoadAudit ledger)
        {
            float position=0f, velocity=0f, peakKnee=0f;
            int observedKnee=0, last=Seed, conditional=0, kneeChecked=0, checkedRows=0, firstPredictedOutside=0;
            string reason=null;
            var trail=new OrdinaryFootEntry.Trail();
            int searchCount=Math.Min(_count,MaxEndpoints+1);
            for (int i=0;i<searchCount;i++)
            {
                ref readonly var s=ref _rows[i];
                last=s.Local;
                if (i>0 && !(s.EndpointError<=LandingFootTraction.LandingMargin))
                { reason="NativeEndpointMismatch";break; }
                reason=CheckGeometry(s,position,out var bottom,out var gap);
                checkedRows++;
                if (s.Knee.HasValue) { observedKnee++; peakKnee=MathF.Max(peakKnee,s.Knee.Value); }
                if (reason==null && s.Strong)
                {
                    if (!s.HasEntry) reason="MissingEntryReceipt";
                    else
                    {
                        var decision=trail.Observe(s.Entry,true,bottom);
                        if (trail.DepthLatch!=0) reason="CandidateDepthLatch";
                        else if (decision==OrdinaryFootEntry.Decision.Ordinary)
                        {
                            conditional=last;
                            if (observedKnee==checkedRows) kneeChecked=last;
                            reason=kneeChecked!=0 ? "ConditionalOrdinary" : "GeometryOnlyKneeUnknown";
                        }
                    }
                }
                float command=float.NaN, extra=float.NaN, shift=position;
                if (reason==null && i+1<searchCount) reason=Advance(s,i<pulses,ref position,ref velocity,out command,out extra);
                float nextGap=float.IsFinite(command) ? (s.ForecastGap+Vector3.up*position).magnitude : float.NaN;
                if (firstPredictedOutside==0 && nextGap>RightReleaseDescent.Radius) firstPredictedOutside=last+1;
                var room=new RightReleaseDescent.VerticalRoom(s.Min,s.Gap,s.Surface);
                b.Append("\nRIGHT_POST_PRECONTACT_DEPTH_STEP_V042330/origin-seed-pulses-local=").Append(origin).Append('|').Append(Seed).Append('|').Append(pulses).Append('|').Append(last)
                    .Append("/native-trial-shift-ankle-kneeMm=").Append(Mm(s.Min)).Append('|').Append(Mm(bottom)).Append('|').Append(Mm(shift)).Append('|').Append(Mm(gap)).Append('|').Append(Mm(s.Knee??float.NaN))
                    .Append("/bufferedRiseNeed-roomMm=").Append(Mm(room.Need)).Append('|').Append(Mm(room.Upper))
                    .Append("/nativeCornerOrHeightResidualMm=").Append(Mm(s.EndpointError))
                    .Append("/nextTrendAnkleMm=").Append(Mm(nextGap)).Append("/priorShinTrendErrorMm=").Append(Mm(s.LowerError))
                    .Append("/nextNetAy-extraAboveFeedback=").Append(N(command)).Append('|').Append(N(extra));
                if (conditional!=0)
                    AppendLoad(b,origin,pulses,i,position,velocity,kneeChecked!=0,ledger);
                if (reason!=null) break;
            }
            bool searchLimit=searchCount==MaxEndpoints+1 && (_end==null || _endLocal>last);
            b.Append("\nRIGHT_POST_PRECONTACT_DEPTH_LANE_V042330/origin-seed-pulses=").Append(origin).Append('|').Append(Seed).Append('|').Append(pulses)
                .Append("/end-local=").Append(reason??(searchLimit ? "EvidenceLimit" : _end??"Open")).Append('|').Append(last)
                .Append("/geometryEntry=").Append(conditional).Append("/kneeCheckedEntry=").Append(kneeChecked)
                .Append("/firstTrendOutside=").Append(firstPredictedOutside).Append("/kneeKnown-checked-peakMm=").Append(observedKnee)
                .Append('|').Append(checkedRows).Append('|').Append(Mm(observedKnee>0?peakKnee:float.NaN)).Append("/authority=READ_ONLY");
        }

        internal void Append(StringBuilder b,int origin,RightFormalLoadAudit ledger)
        {
            b.Append("\nRIGHT_POST_PRECONTACT_DEPTH_WINDOW_V042330/origin-seed=").Append(origin).Append('|').Append(Seed)
                .Append("/nativeStrong-latch-miss=").Append(_strong).Append('|').Append(_latch).Append('|').Append(_miss)
                .Append("/end-local=").Append(_end??"Open").Append('|').Append(Open?Seed+_count-1:_endLocal);
            AppendLane(b,origin,1,ledger);
            AppendLane(b,origin,2,ledger);
        }
        private static string N(float v) => RightFormalLoadAudit.Number(v);
        private static string Mm(float v) => N(v*1000f);
    }
}
