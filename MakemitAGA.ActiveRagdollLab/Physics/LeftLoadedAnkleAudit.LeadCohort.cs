using System;
using System.Text;
using Brake = MakemitAGA.ActiveRagdollLab.Physics.LeftLoadedAnkleBrake;
using Frame = MakemitAGA.ActiveRagdollLab.Physics.LeftReleaseContact.Frame;
using Motion = MakemitAGA.ActiveRagdollLab.Physics.FootLandingOpportunityAudit.SourceKind;
using UnityEngine;

namespace MakemitAGA.ActiveRagdollLab.Physics
{
    internal sealed partial class LeftLoadedAnkleAudit
    {
        private sealed partial class Rolling
        {
            internal enum LeadGroup { None, Ordinary, Near, Early }
            private enum BoutEnd { Release, LoadLost, MotionExit, NonPositive, UnreadImpulse, Gate, Stop, Broken }
            private readonly LeadBook _leadBook;

            internal void ObserveLeadInterval(in Interval now) => _leadBook.Observe(now);
            internal LeadGroup SelectLead(in Frame f,in Interval previous,in Interval now,float rate,float forecast2)
            {
                float forecast3=now.Solve.After.magnitude+3f*f.Step.Dt*rate;
                var group=_leadBook.Select(forecast2,forecast3);
                if (group==LeadGroup.None) return group;
                Open(f,previous,now,rate,forecast2,group==LeadGroup.Early ? OriginKind.ThreeStepLead : OriginKind.MotionControl,group);
                return group;
            }
            internal void AppendLead(StringBuilder b) => _leadBook.Append(b,_origins,_overflow);

            // Group membership uses completed solves only. Release, a later warning, and a
            // future gate are outcomes. They must never select samples retrospectively.
            private sealed class LeadBook
            {
                private struct Result
                {
                    internal int Number, Bout, Origin, Source, Solves;
                    internal LeadGroup Group;
                    internal End End;
                    internal float Age, Gap, Two, Three;
                    internal Brake.Trial Trial;
                    internal bool UnloadedPeer, PhysicalAtOrigin;
                    internal float PeakRight;
                    internal Vector3 NativeAnkles;
                    internal Vector3 H1, H2, H3;
                    internal int KnownMask, WithinMask, MatchMask;
                }
                private struct BoutResult
                {
                    internal int Number, First, Last, Early;
                    internal BoutEnd End;
                }
                private struct Counts
                {
                    internal int Selected, DirectGate, Released, Clear3, Censored, FeasibleUnloaded, ThreeMatched, ThreeWithin;
                }
                private struct GateTiming
                {
                    internal int Number, Lower, PreCount;
                    internal Frame Gate, First, Second, Third;
                    internal bool Stale;
                }

                private readonly Counts[] _counts=new Counts[4];
                private readonly int[,] _ends=new int[2,Enum.GetValues(typeof(BoutEnd)).Length];
                private readonly BoutResult[] _bouts=new BoutResult[DetailCapacity];
                private readonly Result[] _rows=new Result[DetailCapacity];
                private readonly int[] _boundedThroughGate=new int[3];
                private readonly GateTiming[] _gateRows=new GateTiming[4];
                private int _positiveSteps, _groups, _starts, _lateFirst, _gates;
                private int _boutFirst, _boutLast, _earlyLocal, _warnedBeforeFive;
                private bool _twoSeen;
                internal int Bout { get; private set; }
                private Frame _first, _second, _third, _lastEndpoint;
                private int _clockSamples, _lastLower;

                internal void Observe(in Interval now)
                {
                    // Keep the last three PRE clocks of the actual full-load solves independently
                    // of candidate eligibility. An age refreshed on the gate step cannot erase them.
                    _first=_second; _second=_third; _third=now.Pre.Frame;
                    _clockSamples=Math.Min(3,_clockSamples+1);
                    _lastEndpoint=now.End; _lastLower=now.Pre.Lower;
                    if (FootLandingOpportunityAudit.ClassifySource(now.Pre.Motion)!=Motion.Motion)
                    { Close(BoutEnd.MotionExit); return; }
                    if (!now.Solve.ReadImpulse || !float.IsFinite(now.Solve.GroundY))
                    { Close(BoutEnd.UnreadImpulse); return; }
                    if (now.Solve.GroundY<=0f) { Close(BoutEnd.NonPositive); return; }
                    if (_positiveSteps==0) { _starts++; _boutFirst=now.Pre.Frame.Local; }
                    _boutLast=now.End.Local;
                    if (_positiveSteps<RequiredGroundSteps && ++_positiveSteps==RequiredGroundSteps)
                    {
                        Bout++;
                        if (_twoSeen) _warnedBeforeFive++;
                    }
                }

                internal LeadGroup Select(float two,float three)
                {
                    if (_positiveSteps==0 || !float.IsFinite(two) || !float.IsFinite(three)) return LeadGroup.None;
                    if (two>=Brake.Gate)
                    {
                        if (!_twoSeen && _positiveSteps>=RequiredGroundSteps && !Has(LeadGroup.Early)) _lateFirst++;
                        _twoSeen=true;
                        return LeadGroup.None;
                    }
                    if (_positiveSteps<RequiredGroundSteps) return LeadGroup.None;
                    var group=three>=Brake.Gate ? LeadGroup.Early : three>=Brake.BufferedTarget ? LeadGroup.Near : LeadGroup.Ordinary;
                    if (Has(group) || _twoSeen) return LeadGroup.None;
                    _groups|=1<<(int)group;
                    if (group==LeadGroup.Early) _earlyLocal=_boutLast;
                    _counts[(int)group].Selected++;
                    return group;
                }
                private bool Has(LeadGroup group) => (_groups&(1<<(int)group))!=0;
                private void Close(BoutEnd reason)
                {
                    if (_positiveSteps>=RequiredGroundSteps)
                    {
                        _ends[Has(LeadGroup.Early)?1:0,(int)reason]++;
                        _bouts[DetailIndex(Bout)]=new BoutResult { Number=Bout, First=_boutFirst, Last=_boutLast,
                            Early=_earlyLocal, End=reason };
                    }
                    _earlyLocal=0;
                    _positiveSteps=0; _groups=0; _twoSeen=false;
                }

                internal void Break(End reason)
                {
                    Close(reason switch { End.Release=>BoutEnd.Release, End.LoadLost=>BoutEnd.LoadLost,
                        End.Stop=>BoutEnd.Stop, _=>BoutEnd.Broken });
                    _clockSamples=0; _first=_second=_third=_lastEndpoint=default; _lastLower=0;
                }

                private static bool Stale(in Frame f) => f.ClockValid && float.IsFinite(f.Age) &&
                    f.Age>FootContactGeometryLimits.RecoveryMaxSourceAgeSeconds;
                private static bool AgeKnown(in Frame f) => f.ClockValid && float.IsFinite(f.Age) && f.Age>=0f;
                internal void Gate(in Frame gate,int lower)
                {
                    bool joined=Same(_lastEndpoint,gate) && lower==_lastLower;
                    var record=new GateTiming { Number=++_gates, Gate=gate, Lower=lower };
                    if (joined)
                    {
                        record.First=_first; record.Second=_second; record.Third=_third;
                        record.PreCount=_clockSamples;
                        record.Stale=Stale(_first)||Stale(_second)||Stale(_third);
                    }
                    // Preserve the first three anchors and the most recent one.
                    _gateRows[Math.Min(_gates,_gateRows.Length)-1]=record;
                    Close(joined ? BoutEnd.Gate : BoutEnd.Broken);
                }

                internal void Record(ref Window w)
                {
                    ref var count=ref _counts[(int)w.Group];
                    var r=new Result { Number=w.Number, Bout=w.Bout, Origin=w.Start.Local, Source=w.Start.Source.Sequence,
                        Group=w.Group, End=w.Closure, Solves=w.Solves,
                        Gap=w.Ankle.magnitude, Two=w.Forecast, Three=w.Forecast3, Trial=w.Three };
                    ref var c=ref w.First.Commands;
                    // The settled point supplies identity and geometry. Only the scheduled
                    // PRE has populated source age, including a legitimate zero.
                    r.Age=Same(w.Start,c.Frame) ? c.Frame.Age : float.NaN;
                    r.UnloadedPeer=Brake.RightUnloaded(c);
                    r.PhysicalAtOrigin=c.OnPhysicalTrajectory;
                    r.PeakRight=float.NaN;
                    bool early=w.Group==LeadGroup.Early;
                    if (early && w.Three.State==Brake.Status.Feasible && r.UnloadedPeer && !r.PhysicalAtOrigin) count.FeasibleUnloaded++;
                    for (int h=1;h<=w.Solves;h++)
                    {
                        ref var o=ref At(ref w,h);
                        var actual=o.Interval;
                        float native=actual.Solve.After.magnitude;
                        if (h==1) r.NativeAnkles.x=native;
                        else if (h==2) r.NativeAnkles.y=native;
                        else r.NativeAnkles.z=native;
                        int bit=1<<(h-1);
                        if (o.RightAnkleKnown && float.IsFinite(o.RightAnkle))
                            r.PeakRight=float.IsNaN(r.PeakRight) ? o.RightAnkle : Math.Max(r.PeakRight,o.RightAnkle);
                        if (Comparison(ref w,h)==Native.Matched && actual.Points.Known &&
                            HipPointPairMobility.V(actual.Points.Knee) && HipPointPairMobility.V(actual.Points.Hip) &&
                            actual.Solve.GroundY>0f && Brake.RightUnloaded(o.Commands) && o.RightAnkleKnown && o.RightAnkle<Brake.Gate) r.MatchMask|=bit;
                        if (!early || !Conditional(ref w,h,w.Three,out var gap) ||
                            !HipPointPairMobility.V(gap)) continue;
                        r.KnownMask|=bit;
                        if (Within(gap,c)) r.WithinMask|=bit;
                        if (h==1) r.H1=gap;
                        else if (h==2) r.H2=gap;
                        else r.H3=gap;
                    }
                    switch (w.Closure)
                    {
                        case End.Gate1: case End.Gate2: case End.Gate3:
                            count.DirectGate++;
                            int through=(1<<r.Solves)-1;
                            if (early && r.MatchMask==through && r.WithinMask==through)
                                _boundedThroughGate[r.Solves-1]++;
                            break;
                        case End.Release: count.Released++; break;
                        case End.Clear3: count.Clear3++; break;
                        default: count.Censored++; break;
                    }
                    if (r.MatchMask==7 && w.Closure==End.Clear3)
                    {
                        count.ThreeMatched++;
                        if (early && r.WithinMask==7) count.ThreeWithin++;
                    }
                    int index=DetailIndex(r.Number);
                    if (_rows[index].Number<r.Number) _rows[index]=r;
                }

                private static string Clock(in Frame f) => f.ClockValid ?
                    f.Local+"|"+f.Source.Sequence+"|"+Mm(f.Age)+"|"+Mm(f.Source.Dt) : "NA";
                private static string Joint(bool known,Vector3 gap) => known ? JointMm(gap) : "NA";
                internal void Append(StringBuilder b,int origins,int overflow)
                {
                    foreach (var g in _gateRows)
                    {
                        if (g.Number==0) continue;
                        bool complete=g.PreCount==3 && AgeKnown(g.First) && AgeKnown(g.Second) && AgeKnown(g.Third);
                        b.Append("\nLEFT_ANKLE_GATE_CLOCK_V042080/epoch-shared-lower=").Append(g.Gate.Step.Epoch).Append('|')
                            .Append(g.Gate.Step.Sequence).Append('|').Append(g.Lower).Append("/prior=")
                            .Append(g.Stale ? "StaleInput" : complete ? "WithinAgeLimit3" : "Incomplete")
                            .Append("/pre3=").Append(Clock(g.First)).Append("/pre2=").Append(Clock(g.Second))
                            .Append("/pre1=").Append(Clock(g.Third)).Append("/gate=").Append(Clock(g.Gate))
                            .Append("/provenance=PRIOR_FULL_SOLVES/externalCause=UNDETERMINED");
                    }
                    foreach (var span in _bouts)
                    {
                        if (span.Number==0) continue;
                        b.Append("\nLEFT_LEAD_BOUT_V042080/bout-firstPre-lastEndpoint=").Append(span.Number).Append('|').Append(span.First)
                            .Append('|').Append(span.Last).Append("/firstEarly=").Append(span.Early).Append("/end=").Append(span.End);
                    }
                    for (int j=0;j<Math.Min(origins,DetailCapacity);j++)
                    {
                        int number=j<PrefixCount ? j+1 : Math.Max(PrefixCount+1,origins-TailCount+1)+j-PrefixCount;
                        ref var r=ref _rows[DetailIndex(number)];
                        if (r.Number!=number) continue;
                        b.Append("\nLEFT_LEAD_WINDOW_V042080/bout-origin-source=").Append(r.Bout).Append('|').Append(r.Origin).Append('|')
                            .Append(r.Source).Append("/group=").Append(r.Group).Append("/ageMs=").Append(Mm(r.Age))
                            .Append("/gap-two-threeMm=").Append(Mm(r.Gap)).Append('|').Append(Mm(r.Two)).Append('|').Append(Mm(r.Three))
                            .Append("/choice=").Append(r.Group==LeadGroup.Early ? r.Trial.State.ToString() : "NoTrigger")
                            .Append("/downA=").Append(r.Trial.State==Brake.Status.Feasible ? N(r.Trial.DownA) : "NA")
                            .Append("/originPeerKnownUnloaded=").Append(r.UnloadedPeer).Append("/existingBrakeTrajectory=").Append(r.PhysicalAtOrigin).Append("/end-solves=").Append(r.End).Append('|').Append(r.Solves)
                            .Append("/nativeAnkleH1-H2-H3mm=").Append(r.Solves>=1 ? Mm(r.NativeAnkles.x) : "NA").Append('|')
                            .Append(r.Solves>=2 ? Mm(r.NativeAnkles.y) : "NA").Append('|').Append(r.Solves>=3 ? Mm(r.NativeAnkles.z) : "NA")
                            .Append("/rightPeakAnkleMm=").Append(Mm(r.PeakRight))
                            .Append("/shadowH1Mm=").Append(Joint((r.KnownMask&1)!=0,r.H1))
                            .Append("/shadowH2Mm=").Append(Joint((r.KnownMask&2)!=0,r.H2)).Append("/shadowH3Mm=").Append(Joint((r.KnownMask&4)!=0,r.H3))
                            .Append("/matchedMask-withinMask=").Append(r.MatchMask).Append('|').Append(r.WithinMask);
                    }
                    b.Append("\nLEFT_LEAD_COHORT_V042080/movingPositiveRuns-fiveSolved=").Append(_starts).Append('|').Append(Bout)
                        .Append("/warnedBeforeFive=").Append(_warnedBeforeFive).Append("/twoFirstAfterFive=").Append(_lateFirst)
                        .Append("/boutsOmitted=").Append(Math.Max(0,Bout-DetailCapacity)).Append("/omitted-overflow=").Append(Math.Max(origins-DetailCapacity,0))
                        .Append('|').Append(overflow).Append("/earlyMatchedWithinThroughGateH1-H2-H3=").Append(string.Join("|",_boundedThroughGate))
                        .Append("/gateClockOmitted=").Append(Math.Max(0,_gates-_gateRows.Length));
                    foreach (var group in new[]{LeadGroup.Ordinary,LeadGroup.Near,LeadGroup.Early})
                    {
                        var c=_counts[(int)group];
                        b.Append('/').Append(group).Append("-selected-gate-release-clear3-censored-feasibleUnloaded-matchedClear3-shadowWithin3=")
                            .Append(c.Selected).Append('|').Append(c.DirectGate).Append('|').Append(c.Released).Append('|').Append(c.Clear3)
                            .Append('|').Append(c.Censored).Append('|').Append(c.FeasibleUnloaded).Append('|').Append(c.ThreeMatched).Append('|').Append(c.ThreeWithin);
                    }
                    foreach (BoutEnd reason in Enum.GetValues(typeof(BoutEnd)))
                        b.Append('/').Append(reason).Append("-boutsWithoutEarly-withEarly=").Append(_ends[0,(int)reason]).Append('|').Append(_ends[1,(int)reason]);
                    b.Append("/thresholds=29_30mm/authority=READ_ONLY/nativeContactCredit=NONE");
                }
            }
        }
    }
}
