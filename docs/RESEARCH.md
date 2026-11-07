# Optional research workspace

Runtime code and ordinary regression tests live here. Experiment Java, benchmark
entry points, protocols and evidence live in the sibling tawami-research directory.
The default build does not need it.

From this directory:

```powershell
.\gradlew.bat --offline build
.\gradlew.bat --offline "-PresearchRoot=../tawami-research" researchClasses
.\gradlew.bat --offline "-PresearchRoot=../tawami-research" researchTest
```

Optional task names (collisionReplay, gpuSpringProbe, etc.) are retained when the
researchRoot property is supplied. Local-asset benchmarks still require their
explicit input metadata and opt-in environment; compiling research is not a
performance measurement. Research tasks use the research directory as their
working directory. Preserve raw results there, outside this source repository.
