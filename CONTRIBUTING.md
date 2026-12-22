# Contributing

Thank you for taking an interest in this project. Contributions that improve reproducibility, correctness, documentation, accessibility, or test coverage are welcome.

## Before opening an issue

- Search existing issues to avoid duplicates.
- Include the repository revision, operating system, Python version, and the exact command you ran.
- For bugs, provide a small reproducible example and the observed versus expected behaviour.
- Do not upload private, personal, export-controlled, security-sensitive, or otherwise restricted material.

## Development setup

Use a virtual environment and install the repository's top-level dependencies:

```bash
python -m venv .venv
# macOS / Linux
source .venv/bin/activate
# Windows PowerShell
# .venv\Scripts\Activate.ps1

python -m pip install --upgrade pip
python -m pip install -r requirements.txt
```

Some experiment code has additional dependencies. Follow the instructions in the relevant subdirectory README before running those experiments.

## Tests

Run the geolocation tests using the command documented by the project:

```bash
cd task3_geolocation
python -m pytest -q
```

This currently covers the documented geolocation checks. If a change affects another experiment or analysis script, include the relevant validation command and its output in your pull request.

## Pull requests

1. Create a branch from the current `main` branch.
2. Keep changes focused; avoid mixing unrelated refactors with scientific or numerical changes.
3. Add or update tests when behaviour changes.
4. Update documentation when commands, assumptions, inputs, outputs, or limitations change.
5. Describe the motivation, implementation, validation performed, and any known limitations.
6. Do not commit generated model weights, large datasets, credentials, or other restricted files unless their redistribution rights and repository policy are clear.

Please distinguish measured results from simulated or modelled results. Do not silently change benchmark splits, thresholds, calibration assumptions, or evaluation procedures; document such changes so results remain interpretable.

## Scientific and safety considerations

This repository contains research and design work related to runway foreign-object-debris detection and GNSS-free UAV navigation. It is not certified aviation equipment or a validated flight-control system. Do not use it as the sole basis for operational aviation or flight-safety decisions.

Contributions should preserve data provenance, disclose limitations, and avoid overstating what experiments establish. If you are unsure whether data or a model can be redistributed, open an issue describing the source and ask before adding it.
