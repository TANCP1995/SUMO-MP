# Changelog

## [1.0.3]

- Add configurable effective observation lengths for upstream and downstream pressure states.
- Support independent observation regions for Q-MP, PW-MP, CV-MP and VT-MP.
- Track vehicle entry times into virtual observation regions and compute segment-specific free-flow travel times.
- Preserve full-link topology, physical storage, service models and load estimation.
- Preserve original control behavior when observation lengths are unspecified or exceed logical-link lengths.
- Add unit tests and validate against three SUMO networks.

## [1.0.2]

- Prepare the first public release under the Eclipse Public License 2.0 (EPL-2.0).
- Add software authorship and Zenodo archival metadata.
- Include the license in the Python distribution. Control algorithms and defaults are unchanged.

## [1.0.1]

- Recognize near-side channelized turns in both left- and right-hand traffic.
- Preserve explicit U-turns as side movements at verified channelized endpoints.
- Allow a compatible main continuation when its opposite direction changes speed or permissions at a verified channelized endpoint.
- Add mirrored topology regressions. Signal timing and pressure algorithms unchanged.

## [1.0.0]

Initial release of SUMO-MP.
