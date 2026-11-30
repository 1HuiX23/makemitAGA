using System.Text;
using Tick = MakemitAGA.ActiveRagdollLab.Physics.BilateralFootTransitionTrace.Tick;

namespace MakemitAGA.ActiveRagdollLab.Physics
{
    internal sealed partial class RightPostPrecontactAudit
    {
        private sealed class PreparationLog
        {
            private readonly (int origin,MissPreparation bout)[] _rows=new (int,MissPreparation)[2*OriginLimit];
            private int _kept, _omitted;
            internal int Seen;

            internal void Read(ref MissPreparation bout,int origin,in Tick t,bool free)
            {
                if (!bout.Read(t,free))
                {
                    Store(ref bout,origin,false);
                    bout.Read(t,free);
                }
                if (bout.Closed) Store(ref bout,origin,free && t.Motion=="STEADY" && !RightReleaseIssuedSequence.Strong(t));
            }

            internal void Store(ref MissPreparation bout,int origin,bool previousWasWeak)
            {
                if (!bout.Closed) return;
                if (_kept<_rows.Length) _rows[_kept++]=(origin,bout);
                else _omitted++;
                bout=bout.NextBout(previousWasWeak);
            }

            internal void Append(StringBuilder b,bool open)
            {
                b.Append("\nRIGHT_POST_PRECONTACT_PREPARATION_SUMMARY_V042320/steadyMisses-saved-omitted-open-outsideBouts=")
                    .Append(Seen).Append('|').Append(_kept).Append('|').Append(_omitted).Append('|').Append(open ? 1 : 0)
                    .Append('|').Append(Seen-_kept-_omitted-(open ? 1 : 0));
                for (int i=0;i<_kept;i++) _rows[i].bout.Append(b,_rows[i].origin);
            }
        }

        // Follow one strong-support bout, retaining the continuous depth history of the free shoe.
        // Freeze the owner's footprint, five probes, identity hold and confirmation. Replacing
        // only the vertical clearance gives a necessary timing check, never a contact receipt.
        internal struct MissPreparation
        {
            private int _last, _lastShared, _lastClear, _deepStart, _beforeDeep, _strongStart, _readyRun, _firstPossible;
            private int _lostQualified, _firstHeld, _nativeBandRun, _firstInBand, _openLatchAtPair;
            private float _priorSole,_pairStartSole,_pairEndSole;
            private int _miss, _latch, _end, _deepAtMiss, _beforeDeepAtMiss;
            private bool _missingOwner, _readyAtMiss, _heldAtMiss, _sawWeak, _boundedStrong, _completeBeforePossible;
            private float _sole, _atFoot, _goal;
            private string _endReason;

            internal bool Tracking => _miss!=0 && _endReason==null;

            internal bool Closed => _endReason!=null;

            // The next bout inherits only the continuous depth prefix. Its gait, identity and
            // eligibility witnesses must be observed again. A clock break clears the prefix in Read.
            internal MissPreparation NextBout(bool previousWasWeak) => new MissPreparation {
                _last=_last, _lastShared=_lastShared, _lastClear=_lastClear, _deepStart=_deepStart,
                _beforeDeep=_beforeDeep, _sawWeak=previousWasWeak };

            // False means this sample closed the previous bout before it was consumed.
            internal bool Read(in Tick t,bool free)
            {
                if (_endReason!=null) return false;
                bool adjacent=_last>0 && _last+1==t.Local && _lastShared+1==t.Step.Sequence;
                if (_last!=0 && !adjacent)
                {
                    if (_miss!=0) { Finish("Discontinuity",t.Local); return false; }
                    this=default;
                }
                bool strong=RightReleaseIssuedSequence.Strong(t);
                if (_miss!=0 && (!free || !strong || t.Motion!="STEADY"))
                {
                    Finish(!free ? "OwnershipChanged" : t.Motion!="STEADY" ? "MotionChanged" : "StrongEnded",t.Local);
                    return false;
                }
                _last=t.Local; _lastShared=t.Step.Sequence;
                if (!free || t.Motion!="STEADY")
                {
                    _lastClear=_deepStart=_beforeDeep=_strongStart=_readyRun=_firstPossible=_firstHeld=_nativeBandRun=_firstInBand=0;
                    _missingOwner=_sawWeak=_boundedStrong=false;
                    return true;
                }
                ObserveDepth(t);

                bool nativeIdentity=t.RightIdentity.Observed && t.RightIdentity.Collider==t.Floor;
                bool receipt=strong && t.Full && nativeIdentity && t.QualifiedIdentity && RightPostPrecontactReplay.HasEntry(t);
                if (!strong)
                {
                    _strongStart=_readyRun=_firstPossible=_firstHeld=_nativeBandRun=_firstInBand=0;
                    _sawWeak=true; _missingOwner=false;
                }
                else
                {
                    if (_strongStart==0) { _strongStart=t.Local; _boundedStrong=_sawWeak; }
                    // When the native probes already reject identity, the absent entry sample is
                    // expected. A missing owner reading despite good probes leaves coverage open.
                    if (!t.RightIdentity.Observed || (t.Full && t.QualifiedIdentity && !receipt)) _missingOwner=true;
                    if (receipt && t.Entry.IdentityHeld && _firstHeld==0) _firstHeld=t.Local;
                    if (_miss!=0 && _lostQualified==0 && t.RightIdentity.Observed && !t.QualifiedIdentity) _lostQualified=t.Local;
                    _readyRun=receipt && t.Entry.NativeInside && t.Entry.LegacyReady ? _readyRun+1 : 0;
                    // A real pair in the height band can coexist with a depth latch from an
                    // earlier solve. Keep that latch in the report, and leave it with its owner.
                    bool realBand=receipt && !OrdinaryFootEntry.TooDeep(t.Entry.NativeSole) &&
                        t.Entry.GeometryReady(false,t.Entry.NativeInside,t.Entry.NativeSole);
                    _nativeBandRun=realBand ? _nativeBandRun+1 : 0;
                    if (_firstInBand==0 && receipt && t.Entry.CanEnter(_nativeBandRun))
                    {
                        _firstInBand=t.Local; _openLatchAtPair=t.RightOpenDepth;
                        _pairStartSole=_priorSole; _pairEndSole=t.Entry.NativeSole;
                    }
                    _priorSole=realBand ? t.Entry.NativeSole : float.NaN;
                    if (_firstPossible==0 && receipt && t.Entry.CanEnter(_readyRun))
                    {
                        _firstPossible=t.Local;
                        _completeBeforePossible=_boundedStrong && !_missingOwner;
                    }
                }
                if (!t.Miss || _miss!=0) return true;
                _miss=t.Local; _latch=t.NativeDepthLatch;
                _deepAtMiss=_deepStart; _beforeDeepAtMiss=_beforeDeep;
                _heldAtMiss=receipt && t.Entry.IdentityHeld;
                _readyAtMiss=receipt; _sole=t.BoxMin; _goal=_atFoot=float.NaN;
                if (SameHeights(t))
                {
                    var h=new PoseHeights(t);_atFoot=h.AtFoot;_goal=h.Goal;
                }
                if (!strong) Finish("NoStrongAtMiss",t.Local);
                return true;
            }

            private void ObserveDepth(in Tick t)
            {
                if (!t.Inside || !float.IsFinite(t.BoxMin)) { _lastClear=_deepStart=_beforeDeep=0; return; }
                if (!OrdinaryFootEntry.TooDeep(t.BoxMin)) { _lastClear=t.Local; _deepStart=_beforeDeep=0; return; }
                if (_deepStart!=0) return;
                _deepStart=t.Local;
                _beforeDeep=_lastClear==t.Local-1 ? _lastClear : 0;
            }

            internal void Finish(string reason,int local)
            {
                if (_miss==0 || _endReason!=null) return;
                _endReason=reason; _end=local;
            }

            internal void Append(StringBuilder b,int origin)
            {
                if (_miss==0) return;
                string timing="Incomplete";
                if (_firstPossible>0)
                    timing=_firstPossible<=_miss ? "AtOrBeforeMiss" : _completeBeforePossible ? "AfterMiss" : "ObservedAfterMissEarlierUnknown";
                else if (_endReason=="StrongEnded" && _boundedStrong && !_missingOwner && _readyAtMiss)
                    timing="NoObservedOverlap";
                b.Append("\nRIGHT_POST_PRECONTACT_PREPARATION_V042310/origin-miss=").Append(origin).Append('|').Append(_miss)
                    .Append("/lastClear-firstDeep-latch=").Append(_beforeDeepAtMiss).Append('|').Append(_deepAtMiss).Append('|').Append(_latch)
                    .Append("/strongStart-ownerAtMiss-heldAtMiss=").Append(_strongStart).Append('|').Append(_readyAtMiss).Append('|')
                    .Append(_readyAtMiss ? _heldAtMiss.ToString() : "NA")
                    .Append("/sole-selectedAtShoe-selectedAtShinMm=").Append(Mm(_sole)).Append('|').Append(Mm(_atFoot)).Append('|').Append(Mm(_goal))
                    .Append("/firstHeld-firstLostQualifiedAfterMiss=").Append(_firstHeld).Append('|').Append(_lostQualified)
                    .Append("/firstHeightNeutral-entryTiming=").Append(_firstPossible).Append('|').Append(timing)
                    .Append("/firstNativeBandPair-openDepthAtPair=").Append(_firstInBand).Append('|').Append(_firstInBand>0 ? _openLatchAtPair.ToString() : "NA")
                    .Append("/nativePairMinMm=").Append(_firstInBand>0 ? Mm(_pairStartSole) : "NA").Append('|').Append(_firstInBand>0 ? Mm(_pairEndSole) : "NA")
                    .Append("/boundedStrongStart=").Append(_boundedStrong).Append("/ownerReadGap=").Append(_missingOwner).Append("/end-local=").Append(_endReason??"Open").Append('|').Append(_end)
                    .Append("/authority=READ_ONLY");
            }
        }
    }
}
