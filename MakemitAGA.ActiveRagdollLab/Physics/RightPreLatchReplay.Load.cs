using System;
using System.Text;
using UnityEngine;

namespace MakemitAGA.ActiveRagdollLab.Physics
{
    internal sealed partial class RightPreLatchReplay
    {
        // The ordinary entry decision occurs at PRE_N. The two load samples are
        // PRE_N+1 and PRE_N+2, after returning to the ordinary free-shoe motor.
        private void AppendLoad(StringBuilder b,int origin,int pulses,int index,float position,float velocity,
            bool entryKneeKnown,RightFormalLoadAudit ledger)
        {
            int entry=_rows[index].Local, measured=0, ready=0, knees=0;
            bool kneeOver=false, outsideBand=false;
            string end=null;
            int at=entry;
            for (int h=1;h<=Following;h++)
            {
                ref readonly var prior=ref _rows[index+h-1];
                if (!prior.Free) { end="NativeFormal"; break; }
                if (index+h>=_count) { at=Math.Max(at,_endLocal); end=_end??"Open"; break; }
                end=Advance(prior,false,ref position,ref velocity,out _,out _);
                if (end!=null) break;
                ref readonly var row=ref _rows[index+h];
                at=row.Local;
                if (!row.Free) { end="NativeFormal"; break; }
                if (!row.Surface || !row.LoadStance) { end=!row.Surface?"IdentityOrSourceLost":"StanceLost"; break; }
                if (!(row.EndpointError<=LandingFootTraction.LandingMargin)) { end="NativeEndpointMismatch"; break; }
                var box=row.Box;
                var rise=Vector3.up*position;
                var foot=box.FootAnkle+rise;
                float bottom=row.Min+position, gap=(row.Gap+rise).magnitude;
                // Translating both COM and ankle preserves the angular lever for all eight corners.
                // The motor forecast used to advance the previous solve is a different quantity.
                float nativePred=RightShoeLoadFollow.AdmissionPrediction(box,box.FootAnkle,box.FootR,
                    row.Com,row.Velocity,row.Angular);
                float pred=nativePred+position+velocity*row.Dt;
                if (!(row.Dt>0f && row.Dt<=StanceLoadAdmission.MaxAgeSeconds && box.Dt==row.Dt &&
                    float.IsFinite(pred) && float.IsFinite(bottom) && float.IsFinite(gap)))
                { end="MissingCornerMotion"; break; }
                var gate=RightShoeLoadFollow.GeometryGate(box,foot,box.FootR,row.Up,bottom,pred,gap,out var ray);
                if (gap>=FootContactGeometryLimits.AnchorValidityMeters || row.Gap.magnitude>=FootContactGeometryLimits.AnchorValidityMeters)
                    gate="HardAnkleGap";
                measured++;
                if (gate=="Ready") ready++;
                if (gate is "CurrentHeight" or "PredictedHeight") outsideBand=true;
                bool kneeKnown=row.Knee.HasValue && float.IsFinite(row.Knee.Value);
                if (kneeKnown)
                {
                    knees++;
                    if (row.Knee.Value>=KneeCharacterJointResponseIsolation.TetherAnchorValidityMeters) kneeOver=true;
                }
                b.Append("\nRIGHT_POST_PRECONTACT_DEPTH_LOAD_STEP_V042350/origin-seed-pulses-entry-local=")
                    .Append(origin).Append('|').Append(Seed).Append('|').Append(pulses).Append('|').Append(entry).Append('|').Append(at)
                    .Append("/bottom-cornerPrediction-ankle-kneeMm=").Append(Mm(bottom)).Append('|').Append(Mm(pred))
                    .Append('|').Append(Mm(gap)).Append('|').Append(Mm(kneeKnown?row.Knee.Value:float.NaN))
                    .Append("/nativeBottom-cornerPredictionMm=").Append(Mm(row.Min)).Append('|').Append(Mm(nativePred))
                    .Append("/shoeShiftMm-speedOffsetYMps=").Append(Mm(position)).Append('|').Append(N(velocity))
                    .Append("/maxAbsRayMm=").Append(Mm(ray)).Append("/gate=").Append(gate);
                if (kneeOver || gate is "HardAnkleGap" or "CandidateIdentityLost" or "CandidateStanceLost")
                { end=kneeOver?"KneeLimit":gate; break; }
            }
            string result="Incomplete";
            if (kneeOver) result="KneeLimit";
            else if (end=="HardAnkleGap") result=end;
            else if (outsideBand) result="OutsideBand";
            else if (ready<measured) result="GeometryRejected";
            else if (measured==Following)
                result=entryKneeKnown && knees==Following ? "TwoGeometrySteps" : "TwoGeometryStepsKneeUnknown";
            b.Append("\nRIGHT_POST_PRECONTACT_DEPTH_LOAD_WINDOW_V042350/origin-seed-pulses-entry=")
                .Append(origin).Append('|').Append(Seed).Append('|').Append(pulses).Append('|').Append(entry)
                .Append("/measured-ready-knownKnees=").Append(measured).Append('|').Append(ready).Append('|').Append(knees)
                .Append("/entryKneeKnown=").Append(entryKneeKnown).Append("/result=").Append(result)
                .Append("/end-local=").Append(end??"TwoEndpoints").Append('|').Append(at)
                .Append("/actualOutcome-steps-Ns=");
            if (_ordinary.Local!=entry) b.Append("NoNativeEntry|NA|NA");
            else if (ledger?.AppendIntervalLoad(b,_ordinary.Step,_ordinary.Source,entry,_ordinary.Root,_ordinary.Body,
                _ordinary.Floor,RightFormalLoadAudit.Start.Ordinary)==null) b.Append("Unknown|NA|NA");
            b.Append("/authority=FREE_GEOMETRY_ONLY");
        }
    }
}
