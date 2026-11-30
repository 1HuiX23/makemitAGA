using System.Text;
using MakemitAGA.ActiveRagdollLab.Runtime;

namespace MakemitAGA.ActiveRagdollLab.Physics
{
    internal sealed partial class RightFootPrecontact
    {
        internal enum CrossingMode { Off, Observe, Apply }
        internal CrossingMode Crossing { get; private set; }

        // Keep acquisition and native ownership independent from the bounded output ledger.
        private struct CrossingRow
        {
            internal Sample Seed;
            internal float Issued;
            internal double SelectedAt;
            internal bool Opened;
            internal int Solves, Verified, Violations, Callbacks, CloseLocal, Last;
            internal End CloseReason;
            internal string Outcome;
        }

        private const int CrossingDetailLimit = 48;
        private CrossingRow[] _crossDetails;
        private CrossingRow _cross;
        private bool _crossUsed, _crossContinuous;
        private string _crossExit;
        private int _crossSeeds, _crossOpens, _crossOrdinary, _crossRecovery, _crossMiss, _crossSaved, _crossCarry;

        private int _crossReads, _crossProjections, _crossReadFaults;
        internal void NoteCrossingReadAttempt() => _crossReads++;
        internal void NoteCrossingProjection() => _crossProjections++;
        internal void NoteCrossingReadFault() => _crossReadFaults++;

        internal static CrossingMode CrossingForArm(string arm) => arm switch {
            PelvisDynamicReceiverIsolation.DynamicHipArmA => CrossingMode.Observe,
            PelvisDynamicReceiverIsolation.DynamicHipArmB => CrossingMode.Apply,
            _ => CrossingMode.Off
        };

        internal bool CrossingFloorMatches(int instanceId) => instanceId != 0 && _last.Support == instanceId;

        internal bool WantsIssuedCrossing(in PhysicsStepContext step, int local)
        {
            var s = _last;
            return Crossing != CrossingMode.Off && !_crossUsed && _crossContinuous && !Tracking &&
                s.Local == local && s.Step.Matches(step) && s.Step.Dt <= MaxSeconds && s.Clock &&
                s.QualifiedIdentity && s.Steady && s.Geometry && s.Fresh && s.PhaseKnown && !s.Lift &&
                s.Root != 0 && s.Body != 0 && s.Continuity > 0 &&
                s.Min > 0f && s.Min <= MaxHeight && s.Gap <= FootContactGeometryLimits.RecoveryMaxAnchorGapMeters;
        }

        internal CrossingMode SelectCrossing(in PhysicsStepContext step, int local, float issued, bool inside)
        {
            if (!WantsIssuedCrossing(step,local) || !inside || !float.IsFinite(issued) || issued > 0f)
                return CrossingMode.Off;
            _crossUsed = true;
            _crossExit = null;
            _cross = new CrossingRow { Seed = _last, Issued = issued, SelectedAt = _time, Last = local };
            _crossSeeds++;
            return Crossing;
        }

        private void CrossingBoundary(in Sample s, bool continuous, bool newSwing)
        {
            if (Crossing == CrossingMode.Off) return;
            _crossContinuous = continuous && !newSwing;
            bool restarted = s.Clock && s.Fresh && ((s.PhaseKnown && (s.Lift || newSwing)) ||
                (s.Geometry && s.Min > MaxHeight));
            // A dropped ray, a held frame, or a temporary timing gap ends attribution. It
            // cannot erase a first miss and award a second chance on the same descent.
            if (!continuous || restarted) _crossExit = "NewSegment";
            if (restarted) _crossUsed = false;
            if (_cross.Seed.Local == 0) return;
            _cross.Last = s.Local;
            if (!s.Steady || !s.QualifiedIdentity || !s.Fresh || !s.Geometry || !s.PhaseKnown)
                _crossExit ??= "EvidenceExit";
            else if (_time - _cross.SelectedAt > MaxSeconds + TimeTolerance)
                _crossExit ??= "ObservationTimeout";
        }

        internal void CrossingDecision(int local, bool ok, bool ordinary, bool recovery, bool firstMiss)
        {
            if (Crossing == CrossingMode.Off) return;
            if (firstMiss) _crossUsed = true;
            if (_cross.Seed.Local == 0) return;
            if (!ok) FinishCrossing("Fault",local);
            else if (_crossExit != null) FinishCrossing(_crossExit, local);
            else if (firstMiss) { _crossMiss++; FinishCrossing("FirstMiss",local); }
            else if (ordinary) { _crossOrdinary++; FinishCrossing("Ordinary",local); }
            else if (recovery) { _crossRecovery++; FinishCrossing("Recovery",local); }
        }

        private void FinishCrossing(string outcome, int local)
        {
            if (_cross.Seed.Local == 0) return;
            _cross.Outcome = outcome;
            if (local > 0) _cross.Last = local;
            if (_crossSaved < CrossingDetailLimit)
            {
                _crossDetails ??= new CrossingRow[CrossingDetailLimit];
                _crossDetails[_crossSaved++] = _cross;
            }
            _cross = default;
        }

        private void ResetCrossingTrace()
        {
            _crossReads = _crossProjections = _crossReadFaults = 0;
            _crossSaved = _crossSeeds = _crossOpens = _crossOrdinary = _crossRecovery = _crossMiss = _crossCarry = 0;
            if (_cross.Seed.Local == 0) return;
            _crossSeeds = _crossCarry = 1;
            if (_cross.Opened) _crossOpens = 1;
        }

        private void AppendCrossings(StringBuilder b)
        {
            if (Crossing == CrossingMode.Off) return;
            int active = _cross.Seed.Local > 0 ? 1 : 0;
            b.Append("\nRIGHT_ZERO_CROSSING_SUMMARY_V042440/mode=").Append(Crossing)
                .Append("/eligibleReads-projected-readFaults=").Append(_crossReads).Append('|').Append(_crossProjections).Append('|').Append(_crossReadFaults)
                .Append("/seeds-opened-ordinary-recovery-firstMiss=").Append(_crossSeeds).Append('|').Append(_crossOpens)
                .Append('|').Append(_crossOrdinary).Append('|').Append(_crossRecovery).Append('|').Append(_crossMiss)
                .Append("/openAtSnapshot-carried-omitted=").Append(active).Append('|').Append(_crossCarry).Append('|').Append(_crossSeeds-_crossSaved-active);
            for (int i=0; i<_crossSaved+active; i++)
            {
                var r = i == _crossSaved ? _cross : _crossDetails[i];
                var s = r.Seed;
                b.Append("\nRIGHT_ZERO_CROSSING_WINDOW_V042440/seed-epoch-shared-source-root-shoe-floor=").Append(s.Local)
                    .Append('|').Append(s.Step.Epoch).Append('|').Append(s.Step.Sequence).Append('|').Append(s.Source.Sequence)
                    .Append('|').Append(s.Root).Append('|').Append(s.Body).Append('|').Append(s.Support)
                    .Append("/current-issued-gapMm=").Append(Milli(s.Min)).Append('|').Append(Milli(r.Issued)).Append('|').Append(Milli(s.Gap))
                    .Append("/opened-solves-verified-violations-callbacks=").Append(r.Opened).Append('|').Append(r.Solves)
                    .Append('|').Append(r.Verified).Append('|').Append(r.Violations).Append('|').Append(r.Callbacks)
                    .Append("/physicalClose-local=").Append(r.CloseReason).Append('|').Append(r.CloseLocal)
                    .Append("/firstOutcome-local=").Append(r.Outcome ?? "OpenAtSnapshot").Append('|').Append(r.Last);
            }
        }
    }
}
