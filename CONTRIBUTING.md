# Contributing to OpenRocket Plus

Thank you for your interest. OpenRocket Plus is a fork of [OpenRocket](https://github.com/openrocket/openrocket)
that adds supersonic and hypersonic aerodynamics.

- **Bugs and questions:** open an issue in this repository's
  [issue tracker](https://github.com/AidanSYu/OpenRocket-Plus/issues). Please do not report OpenRocket Plus
  problems to upstream OpenRocket. Attach the `.ork` file (zipped) and say which version you use. For anything
  that does not belong in a public issue, contact the maintainer, Aidan Yu, at
  [asy22@duke.edu](mailto:asy22@duke.edu).
- **Changes to the aerodynamic models** must cite their sources (report, figure or equation) and keep the
  validation tests passing; see [SUPERSONIC_MODELING.md](SUPERSONIC_MODELING.md). Run `./gradlew test -Pslow`
  before opening a pull request that changes a model.
- **Changes to general features** (UI, file format, motors) are usually better made upstream first; see the
  [upstream contributing guide](https://github.com/openrocket/openrocket/blob/unstable/CONTRIBUTING.md) and
  [developer guide](https://openrocket.readthedocs.io/en/latest/dev_guide/development_overview.html).
- Keep commits focused, with a message that says what changed and why.

Participation in this project is governed by the [Code of Conduct](CODE_OF_CONDUCT.md).
