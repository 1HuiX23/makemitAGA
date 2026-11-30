using System.Text;

namespace MakemitAGA.ActiveRagdollLab.Physics
{
    internal sealed partial class RightReleaseQualification
    {
        private static string N(float x) => RightFormalLoadAudit.Number(x);
        private static string Mm(float x) => RightFormalLoadAudit.Number(1000d*x);
        internal string RuleCoverage => FirstIssue!=0 ? "Issued" : Attempt!=0 ? "MissingCommandOrBudget" :
            MissingPredictions!=0 || MissingStartEvidence!=0 ? "MissingForecastOrReference" :
            End is "Precontact" or "Formal" or "FirstMiss" or "Horizon" ? "ObservedToBoundary" : "Partial";

        internal void Append(StringBuilder b,int origin)
        {
            b.Append("\nRIGHT_RELEASE_QUALIFICATION_WINDOW_V042210/origin=").Append(origin)
                .Append("/warnings-ruleMatches-missingPred-missingRef=").Append(Warnings).Append('|').Append(RuleMatches)
                .Append('|').Append(MissingPredictions).Append('|').Append(MissingStartEvidence)
                .Append("/attempt-firstIssue-offsetSolves-zeroOffsetSolves=").Append(Attempt).Append('|').Append(FirstIssue)
                .Append('|').Append(OffsetSolves).Append('|').Append(ReturnSolves)
                .Append("/nativeMiss-strongStart-firstIdentityHeld-readySamples-conditionalOrdinary=").Append(FirstMiss)
                .Append('|').Append(_entry.StrongStart).Append('|').Append(FirstHeld).Append('|').Append(_entry.ReadySamples).Append('|').Append(Eligible)
                .Append("/minSole-maxGapMm-firstMarginLoss=").Append(Mm(MinSole)).Append('|').Append(Mm(MaxGap)).Append('|').Append(FirstMarginLoss)
                .Append("/end-local=").Append(End??"Open").Append('|').Append(EndLocal).Append("/stepRows=").Append(_rowCount)
                .Append("/authority=CONDITIONED_ON_NATIVE_FREE_SOLVES_NO_CONTACT");
            foreach (var r in _rows) AppendRow(b,origin,r);
            foreach (var r in _landmarks) AppendRow(b,origin,r);
            if (_rowCount>_rows.Count && (_landmarks.Count==0 || _landmarks[_landmarks.Count-1].Local!=_latest.Local)) AppendRow(b,origin,_latest);
            AppendAngles(b,origin);
        }
        private static void AppendRow(StringBuilder b,int origin,in Row r)
        {
            b.Append("\nRIGHT_RELEASE_QUALIFICATION_STEP_V042210/origin-local-shared-source=").Append(origin).Append('|')
                .Append(r.Local).Append('|').Append(r.Shared).Append('|').Append(r.Source)
                .Append("/nativeSole-gap-candidateSole-gapMm=").Append(Mm(r.Native)).Append('|').Append(Mm(r.NativeGap))
                .Append('|').Append(Mm(r.Sole)).Append('|').Append(Mm(r.Gap))
                .Append("/strong-receipt-confirmed-identityHeld-geometryRun-nativeMiss=").Append(r.Strong).Append('|').Append(r.Receipt)
                .Append('|').Append(r.Confirmed).Append('|').Append(r.Held).Append('|').Append(r.Ready).Append('|').Append(r.Miss)
                .Append("/requestedOffsetMm-deltaA=").Append(Mm(r.Offset)).Append('|').Append(N(r.DeltaA));
        }
    }
}
