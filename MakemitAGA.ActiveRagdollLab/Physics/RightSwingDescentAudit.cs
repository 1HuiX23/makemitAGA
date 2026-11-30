using System;
using System.Globalization;
using System.Text;
using UnityEngine;
using Frame = MakemitAGA.ActiveRagdollLab.Physics.LeftReleaseContact.Frame;
using Height = MakemitAGA.ActiveRagdollLab.Physics.LeftHandoffHeight;
using Near = MakemitAGA.ActiveRagdollLab.Physics.RightNearGroundCandidate;
using Phase = MakemitAGA.ActiveRagdollLab.Physics.FootLandingOpportunityAudit.Phase;
using Point = MakemitAGA.ActiveRagdollLab.Physics.RightLandingPhaseAudit.Point;

namespace MakemitAGA.ActiveRagdollLab.Physics
{
    // One observer per target left window. The optional vertical perturbation is applied
    // only to numbers below. Native contact timing, lateral forces, upper-body motion,
    // rotation and feedforward remain conditioned on the recorded native trajectory.
    internal sealed class RightSwingDescentAudit
    {
        internal const int Limit = 8;
        internal const float Horizon = .500f;
        internal enum End { Open, NoUpwardRoom, MissingReceipt, Clock, Evidence, Chain, Peer, PeerRelease,
            Law, HardGap, LowForecast, LowReadback, ContactUnknown, Horizon, NativeDecision, WindowEnd, NativeLoad, NativeWrite, EndOfRecords }
        internal struct Trial
        {
            internal Near.Offset Offset;
            internal float Drop, KneeAy, ShoeAy;
        }
        internal struct PairComparison
        {
            internal int Native, Trial, Both, FirstTrial;
            private int _previousNative, _previousTrial;
            internal void Observe(int local,bool native,bool trial)
            {
                bool nativePair=native && _previousNative>0 && _previousNative==local-1;
                bool trialPair=trial && _previousTrial>0 && _previousTrial==local-1;
                if (nativePair) Native++;
                if (trialPair) { Trial++; if (FirstTrial==0) FirstTrial=_previousTrial; }
                if (trialPair && nativePair) Both++;
                _previousNative=native ? local : 0;
                _previousTrial=trial ? local : 0;
            }
            internal void Append(StringBuilder b) => b.Append("/matchedNative-both-nativeOnly-trialOnly=")
                .Append(Native).Append('|').Append(Both).Append('|').Append(Native-Both).Append('|').Append(Trial-Both);
        }

        private struct NativeRead
        {
            internal Vector3 Bias;
            internal float ShinBias, Min, Pred;
            internal NativeRead(in Point p)
            { Bias=new Vector3(p.HipBias,p.KneeBias,p.Bias); ShinBias=p.Lower-p.SourceAnkle; Min=p.Sole; Pred=p.Pred; }
        }
        private struct Episode
        {
            internal Frame Seed;
            internal NativeRead Down, GateRead;
            internal PairComparison Geometry;
            internal End End;
            internal Near.Status Evidence;
            internal Height.Status Capture;
            internal int EndLocal, Solves, Reads, FirstDown, FirstStrongFive;
            internal int LastRead, PreviewHits, PreviewUnread, PreviewExits, PreviewRejected, PreviewNonzero;
            internal Vector3 Before, Speed, Bias, SeedAnkleBias;
            internal float SeedSole, SeedPred, FreeShoeRise, FreeLowerRise, YRoom, BlockNative, BlockTrial;
            internal float Seconds, Drop, KneeAy, ShoeAy, MaxDrop, NativeMin, ShadowMin, NativePred, ShadowPred, ShadowGap;
        }
        private readonly Episode[] _episodes = new Episode[Limit];
        private int _count, _dropped, _nativeEpisode = -1, _running = -1, _nativePrior, _nativeFirst, _nativePairs;
        private int _firstGate, _nativeSeen, _nativeBreaks;
        private Point _now, _firstLow, _beforeFirstLow;
        private Vector3 _lastSpeed;
        private bool _hasAirSpeed, _latched, _issued, _captured, _needsContact;
        private int _hits, _unread, _exits, _rejected, _nonzero;
        private Near.Offset _offset;
        private Height.Input _lastInput;
        private float _lastDt;
        private FormalCursor _formal;
        internal struct FormalCursor
        {
            internal Frame Entry, Previous;
            internal Height.Input Last;
            internal Near.Offset Offset;
            internal float Seconds;
            internal int Seed, PeerBody, Reads;
            internal PairComparison Geometry;
        }
        internal bool TryFormal(in Frame entry,out FormalCursor cursor)
        {
            cursor=_formal;
            return cursor.Seed!=0 && cursor.Entry.Local==entry.Local && cursor.Entry.Step.Matches(entry.Step) &&
                cursor.Entry.Source.Matches(entry.Source) && cursor.Entry.Body==entry.Body && cursor.Entry.Root==entry.Root &&
                cursor.Entry.Floor==entry.Floor && cursor.Entry.Continuity==entry.Continuity;
        }
        private static bool Finite(float v) => float.IsFinite(v);
        private static string N(float v) => Finite(v) ? v.ToString("G9",CultureInfo.InvariantCulture) : "NA";
        private static string Mm(float v) => N(v*1000f);
        private static string Triple(Vector3 v) => Mm(v.x)+"|"+Mm(v.y)+"|"+Mm(v.z);
        private static bool Observed(in Point p) => p.Fresh && p.Heights && p.NativeBox && p.Inside &&
            Finite(p.Sole) && Finite(p.Pred) && Finite(p.GapY) && Finite(p.GapXZ) && p.GapXZ>=0f &&
            Finite(p.Frame.Gap) && p.Frame.Gap>=0f;
        private static bool Gate(in Point p) => Observed(p) && p.Strong && p.Five && p.Identified;
        // Ignore changes below 1 mm/s so rounded positions and dt cannot manufacture deceleration.
        private const float SpeedResolution = .001f;
        internal static bool Slowing(in Vector3 before,in Vector3 speed) => speed.x < -SpeedResolution &&
            speed.y>SpeedResolution && before.y-speed.y>SpeedResolution &&
            speed.z>SpeedResolution && before.z-speed.z>SpeedResolution;
        internal static bool Deeper(float native,float trial) => trial < -StanceLoadAdmission.MaxPenetrationMeters &&
            trial < native-.0000001f;
        private static float Gap(Vector3 native,float delta) { native.y+=delta; return native.magnitude; }

        internal void Observe(in Point previous,in Point current,bool adjacent)
        {
            _nativeSeen++;
            if (!adjacent && previous.Frame.ClockValid) _nativeBreaks++;
            bool pair=adjacent && Observed(previous) && Observed(current);
            Vector3 v=default;
            if (pair)
            {
                // PRE n to PRE n+1 spans the step that was issued at n.
                v=new Vector3(current.SourceAnkle-previous.SourceAnkle,current.Lower-previous.Lower,
                    current.Shoe-previous.Shoe)/previous.Frame.Step.Dt;
            }
            bool gate=Gate(current);
            if (gate && _firstGate==0) _firstGate=current.Frame.Local;
            if (_firstLow.Frame.Local==0 && Observed(current) && current.Sole < -StanceLoadAdmission.MaxPenetrationMeters)
            {
                _firstLow=current;
                if (pair) _beforeFirstLow=previous;
            }
            bool good=gate && Near.InBand(current.Sole) && Near.InBand(current.Pred) &&
                current.Frame.Gap<=StanceLoadAdmission.MaxAnchorMeters;
            if (good && adjacent && _nativePrior==previous.Frame.Local && _nativePrior!=0)
            { _nativePairs++; if (_nativeFirst==0) _nativeFirst=_nativePrior; }
            _nativePrior=good ? current.Frame.Local : 0;

            if (!pair) _nativeEpisode=-1;
            if (_nativeEpisode>=0)
            {
                ref var last=ref _episodes[_nativeEpisode];
                if (v.z<=0f && last.FirstDown==0)
                { last.FirstDown=current.Frame.Local; last.Down=new NativeRead(current); }
                if (gate && last.FirstStrongFive==0)
                { last.FirstStrongFive=current.Frame.Local; last.GateRead=new NativeRead(current); }
            }
            if (_running>=0) ReadNext(current,adjacent);
            _now=current;
            if (!pair || current.Preview || !current.Free || current.Gait!=Phase.Swing || v.y<=0f || v.z<=0f)
                _latched=false;
            bool airSegment=pair && previous.Free && !previous.Preview && current.Free && !current.Preview;
            bool seed=airSegment && _hasAirSpeed && !_latched && _running<0 &&
                current.Gait==Phase.Swing && current.Sole>StanceLoadAdmission.MaxGapMeters &&
                current.Pred>StanceLoadAdmission.MaxGapMeters && current.Bias>StanceLoadAdmission.MaxAnchorMeters &&
                current.Lower-current.SourceAnkle>StanceLoadAdmission.MaxAnchorMeters && Slowing(_lastSpeed,v);
            if (seed)
            {
                _latched=true;
                if (_count==Limit) { _dropped++; _nativeEpisode=-1; }
                else
                {
                    _running=_count++; _nativeEpisode=_running;
                    _episodes[_running]=new Episode { Seed=current.Frame, Before=_lastSpeed, Speed=v,
                        Bias=new Vector3(current.HipBias,current.KneeBias,current.Bias),
                        SeedAnkleBias=new Vector3(current.HipReferenceBias,current.KneeGoalBias,current.Lower-current.SourceAnkle),
                        NativeMin=float.NaN, ShadowMin=float.NaN, NativePred=float.NaN, ShadowPred=float.NaN, ShadowGap=float.NaN,
                        SeedSole=current.Sole, SeedPred=current.Pred, FreeShoeRise=float.NaN, FreeLowerRise=float.NaN, YRoom=float.NaN,
                        BlockNative=float.NaN, BlockTrial=float.NaN, Drop=float.NaN, KneeAy=float.NaN, ShoeAy=float.NaN };
                    _offset=default; _issued=false; _lastInput=default;
                }
            }
            _hasAirSpeed=airSegment; _lastSpeed=v; _captured=false;
        }

        internal bool Wants(in Runtime.PhysicsStepContext step,int local) => _running>=0 && !_captured &&
            _now.Free && _now.Frame.Local==local && _now.Frame.Step.Matches(step);

        private void Close(End why,int local)
        {
            if (_running<0) return;
            ref var e=ref _episodes[_running]; e.End=why; e.EndLocal=local;
            _running=-1; _issued=false;
        }
        internal void Finish() => Close(End.WindowEnd,_now.Frame.Local);

        private void ReadNext(in Point p,bool adjacent)
        {
            int local=p.Frame.Local;
            if (!adjacent) { Close(End.Clock,local); return; }
            if (!_issued) { Close(End.MissingReceipt,local); return; }
            ref var e=ref _episodes[_running];
            if (_needsContact)
            {
                e.PreviewHits+=_hits; e.PreviewUnread+=_unread; e.PreviewExits+=_exits;
                e.PreviewRejected+=_rejected; e.PreviewNonzero+=_nonzero;
                if (_hits==0 || _unread+_exits+_rejected+_nonzero!=0)
                { Close(End.ContactUnknown,local); return; }
            }
            if (!Observed(p)) { Close(End.Evidence,local); return; }
            e.LastRead=local; e.Reads++; e.Seconds+=_lastDt;
            e.NativeMin=p.Sole; e.NativePred=p.Pred;
            e.ShadowMin=p.Sole+_offset.FootY;
            e.ShadowPred=p.Pred+_offset.FootY+_offset.FootV*p.Frame.Step.Dt;
            float dy=p.GapY+_offset.FootY-_offset.LowerY;
            e.ShadowGap=MathF.Sqrt(p.GapXZ*p.GapXZ+dy*dy);
            if (Deeper(p.Sole,e.ShadowMin) || Deeper(p.Pred,e.ShadowPred)) { Close(End.LowReadback,local); return; }
            if (e.ShadowGap>=_lastInput.Ankle.Hard) { Close(End.HardGap,local); return; }
            if (!p.Free)
            {
                if (p.Ordinary)
                    _formal=new FormalCursor { Entry=p.Frame, Previous=_now.Frame, Last=_lastInput, Offset=_offset,
                        Seconds=e.Seconds, Seed=e.Seed.Local, PeerBody=_lastInput.Right.Foot.Body };
                Close(End.NativeDecision,local); return;
            }
            _issued=false;
        }

        internal void Commands(in Height.Input i,in Near.Parts parts,int leftBody)
        {
            if (!Wants(i.Step,i.Local) || !i.Source.Matches(_now.Frame.Source)) return;
            _captured=true;
            ref var e=ref _episodes[_running];
            e.Capture=i.State;
            e.Evidence=RightLandingPhaseAudit.ChainEvidence(_now,i,leftBody,true);
            if (e.Evidence!=Near.Status.Hold)
            { Close(e.Evidence==Near.Status.Peer ? End.Peer : End.Chain,i.Local); return; }
            if (e.Solves>0)
            {
                if (i.Upper!=_lastInput.Upper || i.Lower!=_lastInput.Lower || i.Hips.Parent!=_lastInput.Hips.Parent ||
                    i.Hips.Left!=_lastInput.Hips.Left || !i.Right.Foot.Follows(_lastInput.Right.Foot))
                { Close(End.Chain,i.Local); return; }
                if (_lastInput.Right.Loaded && !i.Right.Loaded) { Close(End.PeerRelease,i.Local); return; }
            }
            if (!i.Knee.Valid || !i.Ankle.Valid || !i.Knee.InBase || !i.Ankle.InBase ||
                !HipPointPairMobility.V(i.FreeKnee) || !HipPointPairMobility.V(i.FreeDelta) ||
                !Finite(i.FreeSole) || !Finite(i.FreeProjected) || !parts.FootKnown || !parts.LowerKnown ||
                !i.FreeFootprint.ContainsShift(Vector3.zero))
            { Close(End.Law,i.Local); return; }
            if (Gap(i.KneeGap,_offset.LowerY)>=i.Knee.Hard || Gap(new Vector3(_now.GapXZ,_now.GapY,0f),
                _offset.FootY-_offset.LowerY)>=i.Ankle.Hard) { Close(End.HardGap,i.Local); return; }

            // This endpoint is now linked to both current body receipts and a completed prior solve.
            if (e.Reads>0)
            {
                bool gate=Gate(_now);
                e.Geometry.Observe(i.Local,gate && Near.InBand(_now.Sole) && Near.InBand(_now.Pred) &&
                    _now.Frame.Gap<=StanceLoadAdmission.MaxAnchorMeters,
                    gate && Near.InBand(e.ShadowMin) && Near.InBand(e.ShadowPred) && e.ShadowGap<=StanceLoadAdmission.MaxAnchorMeters);
            }
            if (e.Seconds+i.Step.Dt>Horizon+.000001f) { Close(End.Horizon,i.Local); return; }
            if (e.Solves==0)
            {
                e.FreeShoeRise=parts.FootCoast+parts.FootTether;
                e.FreeLowerRise=ShinRise(parts);
                e.YRoom=CommonRoom(i);
            }
            var status=Project(i,parts,_offset,e.Solves==0,out var next);
            if (status==End.LowForecast)
            {
                bool min=Deeper(i.FreeSole,i.FreeSole+next.Offset.FootY);
                e.BlockNative=min ? i.FreeSole : i.FreeProjected;
                e.BlockTrial=e.BlockNative+next.Offset.FootY+(min ? 0f : next.Offset.FootV*i.Step.Dt);
            }
            if (status!=End.Open) { Close(status,i.Local); return; }
            if (e.Solves==0) { e.Drop=next.Drop; e.KneeAy=next.KneeAy; e.ShoeAy=next.ShoeAy; }
            _offset=next.Offset; _lastInput=i; _lastDt=i.Step.Dt; _issued=true; e.Solves++;
            e.MaxDrop=MathF.Max(e.MaxDrop,-_offset.FootY);
            _needsContact=_now.Preview; _hits=_unread=_exits=_rejected=_nonzero=0;
        }

        private static float ShinRise(in Near.Parts p) =>
            p.LowerCoast+p.LowerCommon+p.LowerSpring+p.LowerDamper+p.LowerFeedforward;
        private static float CommonRoom(in Height.Input i)
        {
            float dt=i.Step.Dt;
            return dt*dt*MathF.Min((i.Knee.LimitY+i.Knee.Issued.y)*MathF.Max(0f,1f-i.Knee.Drag*dt),
                (i.Ankle.LimitY+i.Ankle.Issued.y)*MathF.Max(0f,1f-i.Ankle.Drag*dt));
        }

        // Vertical changes preserve native X/Z. For the first solve both COMs lose the
        // same upward displacement. Later solves use the native spring and damper gains
        // about the measured command with the original lateral budget and fixed feedback targets.
        internal static End Project(in Height.Input i,in Near.Parts p,in Near.Offset before,bool first,out Trial trial)
        {
            trial=default;
            float dt=i.Step.Dt;
            if (!(dt>0f && dt<=.1f)) return End.Clock;
            var k=i.Knee; var a=i.Ankle;
            float dk=MathF.Max(0f,1f-k.Drag*dt), df=MathF.Max(0f,1f-a.Drag*dt);
            float rk=dt*dt*dk, rf=dt*dt*df;
            if (!(rf>0f && rk>0f)) return End.Law;
            float ky,fy,drop=0f;
            if (first)
            {
                float shin=ShinRise(p);
                float shoe=p.FootCoast+p.FootTether;
                float room=CommonRoom(i);
                drop=MathF.Min(Near.MaxShift,MathF.Min(room,MathF.Min(shin,shoe)));
                if (!Finite(drop)) return End.Law;
                if (drop<=.000001f) return End.NoUpwardRoom;
                ky=k.Issued.y-drop/rk; fy=a.Issued.y-drop/rf;
            }
            else
            {
                ky=Math.Clamp(k.Issued.y-k.Kp*before.LowerY-k.Kd*before.LowerV,-k.LimitY,k.LimitY);
                fy=Math.Clamp(a.Issued.y+a.Kp*(before.LowerY-before.FootY)+a.Kd*(before.LowerV-before.FootV),-a.LimitY,a.LimitY);
            }
            var end=new Near.Offset { Altered=true, LowerV=(before.LowerV+(ky-k.Issued.y)*dt)*dk,
                FootV=(before.FootV+(fy-a.Issued.y)*dt)*df };
            end.LowerY=before.LowerY+end.LowerV*dt; end.FootY=before.FootY+end.FootV*dt;
            if (!Finite(end.LowerY) || !Finite(end.FootY)) return End.Law;
            if (Gap(i.FreeKnee,end.LowerY)>=k.Hard || Gap(i.FreeDelta,end.FootY-end.LowerY)>=a.Hard) return End.HardGap;
            trial=new Trial { Offset=end, Drop=drop, KneeAy=ky, ShoeAy=fy };
            if (Deeper(i.FreeSole,i.FreeSole+end.FootY) || Deeper(i.FreeProjected,i.FreeProjected+end.FootY+end.FootV*dt))
                return End.LowForecast;
            return End.Open;
        }

        // Runs over the existing completed formal ledger in order. The PRE endpoint is
        // evaluated before checking that solve's native load, additional write or callbacks.
        internal static End AdvanceFormal(ref FormalCursor c,in RightFormalLoadAudit.Step r,bool captured,
            in Height.Input i,in Near.Parts parts)
        {
            var f=r.Frame;
            if (!f.Follows(c.Previous) || !f.FreshSequence || !(f.Step.Dt>0f && f.Step.Dt<=.1f))
                return End.Clock;
            if (!(f.Age>=0f && f.Age<=StanceLoadAdmission.MaxAgeSeconds) || !r.Formal || r.Authorized!=f.Floor ||
                !r.LoadsKnown || !r.Inside || r.GeometryReadFault || !Finite(r.Min) || !Finite(r.Pred) ||
                !(f.Gap>=0f) || !Finite(f.Gap) || !(r.GapXZ>=0f) || !Finite(r.GapXZ) || !Finite(r.GapY))
                return End.Evidence;
            if (!captured || i.Local!=f.Local || !i.Step.Matches(f.Step) || !i.Source.Matches(f.Source)) return End.MissingReceipt;
            var p=new Point { Frame=f };
            if (RightLandingPhaseAudit.ChainEvidence(p,i,c.PeerBody,false,r.Full)!=Near.Status.Hold ||
                i.Upper!=c.Last.Upper || i.Lower!=c.Last.Lower || i.Hips.Parent!=c.Last.Hips.Parent ||
                i.Hips.Left!=c.Last.Hips.Left || !i.Right.Foot.Follows(c.Last.Right.Foot)) return End.Chain;
            if (c.Last.Right.Loaded && !i.Right.Loaded) return End.PeerRelease;
            var d=c.Offset;
            float min=r.Min+d.FootY, pred=r.Pred+d.FootY+d.FootV*f.Step.Dt;
            float gap=Gap(new Vector3(r.GapXZ,r.GapY,0f),d.FootY-d.LowerY);
            if (gap>=c.Last.Ankle.Hard || Gap(i.KneeGap,d.LowerY)>=c.Last.Knee.Hard) return End.HardGap;
            if (Deeper(r.Min,min) || Deeper(r.Pred,pred)) return End.LowReadback;
            c.Reads++;
            bool gate=r.Strong && r.Identity && r.FivePoints && r.Geometry=="GATE" && r.Base=="READY" && Near.AdmissionGeometry(r.Gate);
            c.Geometry.Observe(f.Local,gate && Near.InBand(r.Min) && Near.InBand(r.Pred) && f.Gap<=StanceLoadAdmission.MaxAnchorMeters,
                gate && Near.InBand(min) && Near.InBand(pred) && gap<=StanceLoadAdmission.MaxAnchorMeters);
            if (r.Eligible || r.Loads!=LeftHandoffAudit.Load.Collider) return End.NativeLoad;
            if (r.ShoeWriteAttempt) return End.NativeWrite;
            if (c.Seconds+f.Step.Dt>Horizon+.000001f) return End.Horizon;
            if (Near.CommandEvidence(i)!=Near.Status.Hold || !parts.FootKnown || !parts.LowerKnown) return End.Law;
            var result=Project(i,parts,d,false,out var next);
            if (result!=End.Open) return result;
            if (r.Next!=f.Local+1) return End.EndOfRecords;
            if (!r.HasReading || r.Nonzero!=0 || r.Unread!=0 || r.Rejected!=0 || r.Exit!=0) return End.ContactUnknown;
            c.Last=i; c.Previous=f; c.Offset=next.Offset; c.Seconds+=f.Step.Dt;
            return End.Open;
        }

        internal void UnmatchedCallback()
        {
            if (_running>=0 && _issued && _needsContact) _rejected++;
        }

        internal void Callback(in Frame receipt,int floor,string phase,float impulse)
        {
            if (_running<0 || !_issued || !_needsContact) return;
            var f=_now.Frame;
            if (!f.Step.Matches(receipt.Step) || !f.Source.Matches(receipt.Source) || f.Local!=receipt.Local ||
                f.Body!=receipt.Body || f.Root!=receipt.Root || f.Continuity!=receipt.Continuity || f.Floor!=floor)
            { _rejected++; return; }
            if (phase=="EXIT") { _exits++; return; }
            if (phase!="ENTER" && phase!="STAY") return;
            _hits++;
            if (!Finite(impulse)) _unread++;
            else if (impulse!=0f) _nonzero++;
        }

        private static void AppendNativeRead(StringBuilder b,string key,int local,in NativeRead r)
        {
            if (local==0) return;
            b.Append(key).Append(Triple(r.Bias)).Append('|').Append(Mm(r.ShinBias)).Append('|').Append(Mm(r.Min)).Append('|').Append(Mm(r.Pred));
        }

        // The two poses are already observed. Storing the first low sample requests no extra
        // command capture and does not consume one of the bounded landing-phase witnesses.
        private static void AppendLowPose(StringBuilder b,string field,in Point p)
        {
            b.Append(field);
            if (p.Frame.Local==0) { b.Append("NA"); return; }
            b.Append(Mm(p.RawSole)).Append('|').Append(Mm(p.GoalSole)).Append('|').Append(Mm(p.Sole)).Append('|').Append(Mm(p.Pred));
        }

        internal void Append(StringBuilder b,int origin,int right,bool firstMiss=false)
        {
            b.Append("\nRIGHT_SWING_DESCENT_WINDOW_V042070/leftOrigin-right=").Append(origin).Append('|').Append(right)
                .Append("/seen-breaks-seeds-dropped=").Append(_nativeSeen).Append('|').Append(_nativeBreaks).Append('|').Append(_count).Append('|').Append(_dropped)
                .Append("/nativeFirstStrongFive-firstLow-firstPair-pairs=").Append(_firstGate).Append('|').Append(_firstLow.Frame.Local)
                .Append('|').Append(_nativeFirst).Append('|').Append(_nativePairs);
            if (firstMiss)
            {
                bool hasBefore=_beforeFirstLow.Frame.Local>0;
                string coverage=_firstLow.Frame.Local==0 ? "NoObservedLow" : !hasBefore ? "PriorUnavailable" :
                    _beforeFirstLow.Sole >= -StanceLoadAdmission.MaxPenetrationMeters ? "MeasuredCrossing" : "AlreadyLow";
                b.Append("\nRIGHT_SWING_DESCENT_LOW_V042130/left-entry=").Append(origin).Append('|').Append(right)
                    .Append("/coverage=").Append(coverage).Append("/before-firstLow=").Append(_beforeFirstLow.Frame.Local).Append('|').Append(_firstLow.Frame.Local);
                if (_firstLow.Frame.Local>0)
                {
                    AppendLowPose(b,"/before-raw-control-sole-projMm=",_beforeFirstLow);
                    AppendLowPose(b,"/low-raw-control-sole-projMm=",_firstLow);
                    b.Append("/low-strong-five-identified=").Append(_firstLow.Strong).Append('|').Append(_firstLow.Five).Append('|').Append(_firstLow.Identified);
                    b.Append("/source-shin-shoeDyMm=").Append(hasBefore ? Triple(new Vector3(_firstLow.SourceAnkle-_beforeFirstLow.SourceAnkle,
                        _firstLow.Lower-_beforeFirstLow.Lower,_firstLow.Shoe-_beforeFirstLow.Shoe)) : "NA");
                }
            }
            for (int n=0;n<_count;n++)
            {
                ref var e=ref _episodes[n];
                b.Append("\nRIGHT_SWING_DESCENT_TRIAL_V042070/leftOrigin-seed-shared-source=").Append(origin).Append('|')
                    .Append(e.Seed.Local).Append('|').Append(e.Seed.Step.Sequence).Append('|').Append(e.Seed.Source.Sequence)
                    .Append("/priorSource-shin-shoeMmSec=").Append(Triple(e.Before))
                    .Append("/seedSource-shin-shoeMmSec=").Append(Triple(e.Speed))
                    .Append("/hip-knee-shoeBiasMm=").Append(Triple(e.Bias))
                    .Append("/hipRef-kneeGoal-shinBiasMm=").Append(Triple(e.SeedAnkleBias))
                    .Append("/seedMin-pred-shoeFreeRise-shinFreeRise-budgetMm=").Append(Mm(e.SeedSole)).Append('|').Append(Mm(e.SeedPred))
                    .Append('|').Append(Mm(e.FreeShoeRise)).Append('|').Append(Mm(e.FreeLowerRise)).Append('|').Append(Mm(e.YRoom))
                    .Append("/blockedForecastNative-trialMm=").Append(Mm(e.BlockNative)).Append('|').Append(Mm(e.BlockTrial))
                    .Append("/seedDropMm-kneeAy-shoeAy=").Append(Mm(e.Drop)).Append('|').Append(N(e.KneeAy)).Append('|').Append(N(e.ShoeAy))
                    .Append("/solves-reads-elapsedMs-maxDropMm=").Append(e.Solves).Append('|').Append(e.Reads).Append('|').Append(Mm(e.Seconds)).Append('|').Append(Mm(e.MaxDrop))
                    .Append("/nativeFirstDown-strongFive=").Append(e.FirstDown).Append('|').Append(e.FirstStrongFive)
                    .Append("/lastRead-nativeMin-trialMin-nativePred-trialPred-gapMm=").Append(e.LastRead).Append('|').Append(Mm(e.NativeMin))
                    .Append('|').Append(Mm(e.ShadowMin)).Append('|').Append(Mm(e.NativePred)).Append('|').Append(Mm(e.ShadowPred)).Append('|').Append(Mm(e.ShadowGap))
                    .Append("/conditionalFirstPair-pairs=").Append(e.Geometry.FirstTrial).Append('|').Append(e.Geometry.Trial)
                    .Append("/end-local-receipt-evidence=").Append(e.End).Append('|').Append(e.EndLocal).Append('|').Append(e.Capture).Append('|').Append(e.Evidence)
                    .Append("/previewHits-unread-exits-rejected-nonzero=").Append(e.PreviewHits).Append('|').Append(e.PreviewUnread).Append('|')
                    .Append(e.PreviewExits).Append('|').Append(e.PreviewRejected).Append('|').Append(e.PreviewNonzero);
                e.Geometry.Append(b);
                AppendNativeRead(b,"/downHip-knee-shoe-shinBias-min-predMm=",e.FirstDown,e.Down);
                AppendNativeRead(b,"/strongFiveHip-knee-shoe-shinBias-min-predMm=",e.FirstStrongFive,e.GateRead);
            }
        }
    }
}
