# Changelog

## [0.2.0] - Unreleased

- Replace silent invalid-`dt` zero output with explicit errors.
- Validate configuration and reject non-finite runtime inputs.
- Add conditional and back-calculation anti-windup strategies.
- Add first-order derivative low-pass filtering.
- Add controller reset and diagnostic snapshots.
- Encapsulate configuration and provide checked runtime setters.
- Add tests and an embedded-oriented usage example.
