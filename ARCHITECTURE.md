# Architecture

Tawami currently targets Minecraft 1.21 / Fabric / Java 21. The active mod ID
and Java root package are `tawami` and `me.mzy.tawami`. The repository root
`tawami-mod` holds shared libraries and game targets without limiting MC versions
or future implementation languages.

Read [module boundaries and migration behavior](docs/MODULES.md) before structural
changes, and [model contracts](docs/MODELS.md) before powertrain changes.

The ordinary-Java build in `libraries/` owns simulation, asset assembly and
portable visual processing under `me.mzy.tawami.simulation`, `me.mzy.tawami.assets`
and `me.mzy.tawami.visuals`. The `minecraft/mc-1.21/fabric/` target uses
`me.mzy.tawami.minecraft` for Minecraft entities,
world sampling, rendering integration, networking, entrypoints and mixins.
`PhysicsStepHost` defines the caller-thread input/output barrier; worker physics
must not consult live game state. Renderers consume published snapshots.

Use the existing wrapper: `gradlew.bat --offline build` and
`gradlew.bat --offline runClient`. For independent shared-library validation,
use `gradlew.bat -p libraries --offline build`; it does not configure Loom/MC.
Ordinary tests do not launch Minecraft. Local assets and OpenGL acceptance remain
opt-in. Client runs still use root `run/`; assets are not distributed.

Research is an explicit sibling dependency only when `researchRoot` is supplied;
see [research setup](docs/RESEARCH.md). Preserve [source provenance](SOURCE_PROVENANCE.md)
and [third-party notices](THIRD_PARTY_NOTICES.md). The replacement project license
is undecided; do not relicense code or remove attribution during restructuring.
