using System;
using System.Text;
using Old = MakemitAGA.ActiveRagdollLab.Physics.RightReleaseDescent.Forecast;

namespace MakemitAGA.ActiveRagdollLab.Physics
{
    internal sealed partial class RightReleaseIssuedSequence
    {
        private static string N(float value) => RightFormalLoadAudit.Number(value);
        private static string Mm(float value) => RightFormalLoadAudit.Number(1000d*value);
        internal int Count(Old old,Score s) => _scores[(int)old,(int)s];

        internal void Append(StringBuilder b,int origin)
        {
            b.Append("\nRIGHT_RELEASE_ISSUED_WINDOW_V042220/origin=").Append(origin)
                .Append("/free-predicted-missing-closedForecast-censored=").Append(FreeSteps).Append('|').Append(Forecasts).Append('|')
                .Append(Missing).Append('|').Append(Measured).Append('|').Append(_censored)
                .Append("/firstForecastCross-firstConfirmedIssue-firstNativeMiss=").Append(FirstCross).Append('|').Append(FirstHit).Append('|').Append(FirstMiss)
                .Append("/maxAbsBoxErrorMm=").Append(Mm(MaxError)).Append("/end=").Append(End??"Open");
            for (int i=0;i<=(int)Old.Warn;i++)
            {
                int total=0;
                for (int j=0;j<=(int)Score.NoEndpoint;j++) total+=_scores[i,j];
                if (total==0 && _missingByOld[i]==0) continue;
                b.Append("\nRIGHT_RELEASE_ISSUED_COVERAGE_V042220/origin=").Append(origin).Append("/old=").Append((Old)i)
                    .Append("/hit-falseAlarm-miss-clear-missingCross-missingClear-startedDeep-outsideSupport-noEndpoint=");
                for (int j=0;j<=(int)Score.NoEndpoint;j++) { if (j>0)b.Append('|'); b.Append(_scores[i,j]); }
                b.Append("/missingIssued=").Append(_missingByOld[i]);
            }
            foreach (var r in _pairs) AppendPair(b,origin,r);
            foreach (var r in _exceptions) AppendPair(b,origin,r);
            if (_pairRows>_pairs.Count+_exceptions.Count && (_exceptions.Count==0 || _exceptions[^1].Local!=_lastPair.Local))
                AppendPair(b,origin,_lastPair);
            b.Append("\nRIGHT_RELEASE_ISSUED_POSE_V042220/origin=").Append(origin)
                .Append("/seed-firstExtra-firstStrong-firstHeld-conditionalOrdinary=").Append(Seed).Append('|').Append(FirstExtra).Append('|')
                .Append(FirstStrong).Append('|').Append(_firstHeld).Append('|').Append(ConditionalOrdinary)
                .Append("/pulseSlots-extra-zeroInputReturn-closed=").Append(PulseSlots).Append('|').Append(ExtraSteps).Append('|').Append(ReturnSteps).Append('|').Append(ClosedTrialSteps)
                .Append("/firstSkippedCross-why=").Append(_firstBlockedLocal).Append('|').Append(_firstBlocked??"None")
                .Append("/unknownIssuesBeforeSeed=").Append(_uncertainPrefix)
                .Append("/firstMarginLoss-firstProjectedSpreadRepair=").Append(FirstMarginLoss).Append('|').Append(FirstProjectedRepair)
                .Append("/firstNativeSpreadLoss-trialSpreadLoss-bufferedEndpoint=").Append(_firstNativeSpread).Append('|').Append(_firstTrialSpread).Append('|').Append(_firstBuffered)
                .Append("/maxNativeComOrCornerErrorMm=").Append(Mm(_maxNativeCornerError))
                .Append("/nativeProbeChecks-mismatch=").Append(_nativeProbeChecks).Append('|').Append(_nativeProbeMismatch)
                .Append("/minBox-maxGap-maxSpread-maxShinAnkleShiftMm=").Append(Mm(_minBox)).Append('|').Append(Mm(_maxGap)).Append('|').Append(Mm(_maxSpread)).Append('|').Append(Mm(_maxShin))
                .Append("/end-local=").Append(TrialEnd??(Seed==0 ? "NoObservedEligibleSeed" : "Open")).Append('|').Append(_trialEndLocal)
                .Append("/authority=CONDITIONAL_ANKLE_PAIR_ON_OBSERVED_COM_AND_SHIN_NO_CONTACT");
            foreach (var input in _inputs) input.Append(b,origin);
            foreach (var r in _trials) AppendTrial(b,origin,r);
            foreach (var r in _marks) AppendTrial(b,origin,r);
            if (_trialRows>_trials.Count+_marks.Count && (_marks.Count==0 || _marks[^1].Local!=_lastTrial.Local))
                AppendTrial(b,origin,_lastTrial);
        }

        private static void AppendPair(StringBuilder b,int origin,in PairRow r)
        {
            b.Append("\nRIGHT_RELEASE_ISSUED_STEP_V042220/origin-issue-next=").Append(origin).Append('|').Append(r.Local).Append('|').Append(r.Next)
                .Append("/shared-source=").Append(r.Shared).Append('|').Append(r.Source).Append("/old=").Append(r.Legacy)
                .Append("/gait-strong-swing-near-nativeIdentity=").Append(r.Phase).Append('|').Append(r.Strong).Append('|').Append(r.Swing).Append('|').Append(r.Near).Append('|').Append(r.Qualified)
                .Append("/inside-start-issued-next=").Append(r.Inside).Append('|');
            if (float.IsFinite(r.Forecast)) b.Append(r.ProjectedInside); else b.Append("NA");
            b.Append('|'); if (r.Next!=0) b.Append(r.NextInside); else b.Append("NA");
            b.Append("/start-issued-actualMm=").Append(Mm(r.Start)).Append('|').Append(Mm(r.Forecast)).Append('|').Append(Mm(r.End))
                .Append("/score=").Append(r.Score).Append("/reason=").Append(r.Reason??"Adjacent");
        }
        private static void AppendTrial(StringBuilder b,int origin,in TrialRow r)
        {
            b.Append("\nRIGHT_RELEASE_ISSUED_POSE_STEP_V042220/origin-next=").Append(origin).Append('|').Append(r.Local)
                .Append("/nativeBox-trialBox-trialGapMm=").Append(Mm(r.Native)).Append('|').Append(Mm(r.Box)).Append('|').Append(Mm(r.Gap))
                .Append("/nativeSpread-trialCenter-trialSpreadMm=").Append(Mm(r.NativeSpread)).Append('|').Append(Mm(r.Center)).Append('|').Append(Mm(r.Spread))
                .Append("/nativeIdentity-projectedIdentity-groundEnvelope-inside=").Append(r.NativeIdentity).Append('|').Append(r.ProjectedIdentity).Append('|').Append(r.GroundEnvelope).Append('|').Append(r.Inside)
                .Append("/strong-receipt-held-ready=").Append(r.Strong).Append('|').Append(r.Receipt).Append('|').Append(r.Held).Append('|').Append(r.Ready)
                .Append("/totalTau-extraTau-realizedRelA=").Append(N(r.Torque)).Append('|').Append(N(r.Extra)).Append('|').Append(N(r.RelativeA))
                .Append("/shinAnkleShiftMm-deltaW=").Append(Mm(r.LowerShift)).Append('|').Append(N(r.LowerW))
                .Append("/shinDeltaAngularImpulseXYZ=").Append(N(r.LowerImpulse.x)).Append('|').Append(N(r.LowerImpulse.y)).Append('|').Append(N(r.LowerImpulse.z));
        }
    }
}
