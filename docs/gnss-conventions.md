# GNSS Observation and Signal Conventions

Status: accepted design v0.1. See the [Mathematical Reference](mathematical-reference.md), Section 7, for equations, derivations and assumptions.

## Scope and initial baseline

Build a hardware-independent, undifferenced and uncombined physical observation model first. Support code and Doppler for SPP/velocity, then tight coupling, then carrier-phase RTK. Begin with GPS L1 and extend constellation/signal support incrementally based on recorded observations and available ephemerides. The architecture is not restricted to this first signal.

## Identifiers and observations

- SatelliteId combines constellation and satellite identifier, never a naked PRN.
- SignalId identifies constellation, frequency band and tracking code (not just L1/L2); preserve source identifiers and RINEX mapping.
- Signal-specific wavelength/frequency comes from a signal definition, with satellite channel where applicable.
- GnssEpoch carries a common measurement time, receiver identity, clock validity/reset metadata and observations. Preserve original receiver timestamp and source provenance.
- Observation retains pseudorange in meters, phase in cycles, Doppler in Hz, C/N0, validity flags per observable, lock time, half-cycle status, available standard-deviation indicators, and explicit ambiguity arc identity. Missing is not zero.
- Receiver roles, base coordinates, frame, antenna reference points and correction source are explicit.

## Geometry and corrections

Separate satellite orbit/clock computation, signal transmission time and Earth rotation geometry, atmospheric corrections, signal-dependent biases and antenna effects. Specify the selected correction source and assumptions; never double count relativity, Sagnac or group-delay corrections. Satellite states use an explicit time and frame. Normalize GNSS time scales to GPST through documented conversions, including native ephemeris time conventions.

## Clock and ambiguity state management

Use one reference clock plus ISBs where observable, initially GPS reference. When GPS is unavailable, use an explicit active reference or observable per-system clock representation; preserve state/covariance mapping across changes. Bias/drift are in meters and meters per second. Clock discontinuities trigger explicit handling rather than silently absorbing them into ambiguities.

Ambiguity states have receiver, satellite, signal and continuous-arc identities; double-difference states also need an explicit basis/reference. Break arcs on confirmed slips, lost lock, phase invalidity or relevant half-cycle changes. A reference-satellite change must transform ambiguity states and cross-covariances consistently or reset them explicitly. Do not assume uncalibrated undifferenced phase ambiguities are fixable integers.

## Shared model interface

Keep physical prediction separate from noise models and quality decisions. Conceptual inputs: state view, observation, satellite/geometry/correction context; outputs: predicted measurement and block Jacobians with respect to named tangent variables. The adapter assembles innovation and H, obtains covariance from a separate noise model, and constructs the estimator-specific state layout. Factor graph adapters convert local-coordinate and residual-sign conventions as needed.

Use the same physical predictions for standalone GNSS, loose/tight integration where applicable, and batch factors. The GNSS model evaluates position/velocity at the antenna, using the shared lever-arm model for INS states.

## Differential composition

Construct rover-minus-base single differences and target-minus-reference double differences through a separate observation composition layer. Transform measurements, predictions, Jacobians and the full covariance consistently. Shared reference observations introduce nonzero correlations. Use compatible same-system/same-signal groups initially, with dedicated handling required for GLONASS FDMA. Align base and rover observations by measurement time; do not silently interpolate carrier phase across gaps/slips.

## Quality and validation

Keep per-observable validity and rejection reasons separate from the physical prediction. Define noise models and robust weighting independently. Validate sign, units, signal mapping, satellite state and clock against independent references. Test finite-difference Jacobians, stationary Doppler and known motion, clock/ISB observability, reference-satellite changes, covariance transformation and loss-of-lock/half-cycle handling. Compare SPP and Doppler results with receiver outputs as sanity checks, not independent ground truth.

## Deferred

Exact supported signal list, F9K firmware-specific mapping, broadcast ephemeris implementation, correction models, RTK stochastic model and ambiguity fixing thresholds will be specified with implementation and test data.

## Phase 0.3 implementation notes

The initial `SignalId` catalog uses constellation-specific RINEX suffixes, with a limited subset of GPS, Galileo, BeiDou, GLONASS and QZSS signals. GLONASS FDMA requires an explicit channel; unsupported signals return absence, not a guessed frequency. This is not yet a UBX/RINEX decoder or a declaration of end-to-end constellation support. Satellite number validity is structural until the decoder establishes constellation-specific numbering. See `src/core/signal_id.cpp` and `tests/core/observations_test.cpp`.

`GnssEpoch` and `GnssObservation` retain receiver identity, timing provenance, native signal ID when available, independent validity and uncertainty fields, and phase continuity metadata. Tracking arc assignment, receiver-specific flag interpretation, and clock reset handling are deferred to preprocessing.

### Extended signal catalog

The catalog additionally supports the following separate signal identities. BeiDou B2a uses Data/Pilot in C++ identifiers, matching the RINEX 4.02 D/P tracking suffixes. Legacy BeiDou B2I (7I) is deliberately excluded from the supported catalog; its former enum value is reserved and must not be reinterpreted as another signal. Ordinary QZSS L5 is distinct from L5S.

| SignalId | Nominal frequency (MHz) | RINEX suffix |
| --- | ---: | --- |
| `GalileoE5aI` | 1176.45 | 5I |
| `GalileoE5aQ` | 1176.45 | 5Q |
| `BeidouB3I` | 1268.52 | 6I |
| `BeidouB2aData` | 1176.45 | 5D |
| `BeidouB2aPilot` | 1176.45 | 5P |
| `QzssL5I` | 1176.45 | 5I |
| `QzssL5Q` | 1176.45 | 5Q |

The signal catalog now has 22 known signal identities, excluding Unknown. These additions do not imply receiver hardware support, decoder support or navigation algorithm support. Tests cover each new signal's identity, forward/reverse RINEX mapping, frequency, wavelength, channel handling and observation compatibility.
