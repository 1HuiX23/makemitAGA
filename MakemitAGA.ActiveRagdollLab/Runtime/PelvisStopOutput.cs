using System;
using System.Text;

namespace MakemitAGA.ActiveRagdollLab.Runtime
{
    // Filter the immutable snapshot only after its own archive write returned. Large legacy
    // rows stay reachable in detailed status and TwoBodyReport. Do not split the snapshot.
    internal static class PelvisStopOutput
    {
        internal const string Prefix = "[ARL][PELVIS_TEST_BUNDLE][STOP] ";
        internal const string Archive = "MakemitAGA.ActiveRagdollLab.TwoBodyReport.txt";
        private const string Completed = "[COMPLETED_PELVIS_TEST]";
        private static readonly string[] Keep = {
            "resultScope=", "PELVIS_LEG_REFERENCE_DATASET_READY=", "DYNAMIC_HIP_ANCHOR_PAIR_CONTACT_DATASET_READY=",
            "[PRIMARY_FOOT_AT_FINALIZE]", "[SECONDARY_FOOT_AT_FINALIZE]", "PRIMARY/contactEvidence=", "SECONDARY/contactEvidence=", "[RUNTIME_AT_FINALIZE]", "runtimeSession=", "runtimeClock(",
            "LANDING_COST_", "LANDING_SOURCE_INTERVAL_", "SOURCE_ROTATION_COVERAGE_", "LANDING_HISTORY_EVENT_",
            "LANDING_EVENT_", "LANDING_OPPORTUNITY_TOTALS_", "LEFT_RELEASE_CONTACT_", "LEFT_HANDOFF_AUDIT_",
            "LEFT_HANDOFF_WINDOW_", "LEFT_HANDOFF_STEP_", "LEFT_HANDOFF_BRAKE_OUTCOME_", "LEFT_SUPPORT_RISE_",
            "LEFT_LOADED_", "LEFT_KNEE_", "LEFT_LEAD_", "LEFT_ANKLE_GATE_CLOCK_", "LEFT_NEXT_RIGHT_",
            "RIGHT_FORMAL_LOAD_SUMMARY_", "RIGHT_FORMAL_LOAD_WINDOW_", "RIGHT_FORMAL_LOAD_RELEASE_",
            "FOOT_TRANSITION_V041680/", "RIGHT_SUPPORT_INTERVAL_", "RIGHT_LANDING_COORD_", "RIGHT_APPROACH_ANKLE_", "RIGHT_LANDING_SPEED_", "RIGHT_SHIN_LANDING_", "RIGHT_FREE_CROSSING_", "RIGHT_ZERO_CROSSING_", "RIGHT_FLOOR_DWELL_", "RIGHT_POST_PRECONTACT_", "RIGHT_STRONG_APPROACH_", "RIGHT_FALLING_PREP_", "RIGHT_FREE_HEIGHT_", "RIGHT_CHAIN_HEIGHT_", "RIGHT_SHOE_POSE_LEAD_", "RIGHT_SHOE_LOAD_FOLLOW_", "RIGHT_RELEASE_HEIGHT_", "RIGHT_RELEASE_DESCENT_", "RIGHT_RELEASE_QUALIFICATION_", "RIGHT_RELEASE_ISSUED_", "RIGHT_RELEASE_BUDGET_", "RIGHT_PRECONTACT_LANDING_", "RIGHT_PRECONTACT_ENTRY_",
            "RIGHT_POST_FIRST_BAND_", "RIGHT_SHOE_H2_FORECAST_", "RIGHT_SHOE_H2_CONTINUATION_", "RIGHT_FIRST_READY_SUMMARY_", "RIGHT_BEFORE_FIRST_SUMMARY_", "RIGHT_SHOE_BEFORE_FIRST_SUMMARY_",
            "RIGHT_LANDING_PHASE_", "RIGHT_SWING_DESCENT_", "RIGHT_CALLBACK_", "RIGHT_RETURN_", "RIGHT_APPROACH_RISE_"
        };
        private static bool KeepLine(ReadOnlySpan<char> line)
        {
            foreach (string prefix in Keep)
                if (line.StartsWith(prefix, StringComparison.Ordinal)) return true;
            return false;
        }

        internal static bool Archived(bool writeReturned,string written,string expected) =>
            writeReturned && expected!=null && ReferenceEquals(written,expected);

        internal static string Build(string snapshot,string status,bool target,bool archived)
        {
            const string after = "\n[SESSION_AFTER_STOP]\n";
            if (!target) return Prefix + snapshot + after + status;
            if (!archived) return Full("ArchiveUnavailable", snapshot, after, status);
            if (!snapshot.StartsWith(Completed+"\n",StringComparison.Ordinal))
                return Full("IncompleteCapture",snapshot,after,status);
            int headerEnd=snapshot.IndexOf('\n',Completed.Length+1);
            if (headerEnd<=Completed.Length+1)
                return Full("IncompleteCapture", snapshot, after, status);
            var header=snapshot.AsSpan(Completed.Length+1,headerEnd-Completed.Length-1);
            if (!header.StartsWith("resultScope=COMPLETED_RUN",StringComparison.Ordinal) ||
                header.IndexOf("FINALIZATION_EXCEPTION=",StringComparison.Ordinal)>=0)
                return Full("IncompleteCapture", snapshot, after, status);
            var b=new StringBuilder(Math.Min(snapshot.Length,65536));
            b.Append(Prefix).Append(Completed).Append("\nSTOP_OUTPUT_V042090/mode=Compact/archive=").Append(Archive)
                .Append("/snapshotChars=").Append(snapshot.Length);
            bool tail=false, cleanup=false, dataset=false, left=false, right=false, formal=false, timing=false;
            int start=Completed.Length+1;
            while (start<snapshot.Length)
            {
                int end=snapshot.IndexOf('\n',start);
                if (end<0) end=snapshot.Length;
                var line=snapshot.AsSpan(start,end-start).TrimEnd('\r');
                if (line.SequenceEqual("[NOTICE_AT_FINALIZE]")) tail=true;
                if (tail && line.SequenceEqual("[STOP_CLEANUP]")) cleanup=true;
                if (line.StartsWith("DYNAMIC_HIP_ANCHOR_PAIR_CONTACT_DATASET_READY=",StringComparison.Ordinal)) dataset=true;
                if (line.StartsWith("PRIMARY/contactEvidence=",StringComparison.Ordinal)) left=true;
                if (line.StartsWith("SECONDARY/contactEvidence=",StringComparison.Ordinal)) right=true;
                if (line.StartsWith("RIGHT_FORMAL_LOAD_SUMMARY_",StringComparison.Ordinal)) formal=true;
                if (line.StartsWith("LANDING_COST_V",StringComparison.Ordinal)) timing=true;
                if (tail || KeepLine(line)) b.Append('\n').Append(line);
                start=end+1;
            }
            return cleanup && dataset && left && right && formal && timing ? b.Append(after).Append(status).ToString() :
                Full("IncompleteCapture",snapshot,after,status);
        }
        private static string Full(string why,string snapshot,string after,string status) =>
            Prefix+snapshot+"\nSTOP_OUTPUT_V042090/mode=Full/reason="+why+after+status;
    }
}
