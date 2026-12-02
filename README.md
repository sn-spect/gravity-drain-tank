# Gravity Drain Tank Level Control Simulator

Interactive teaching simulator: nonlinear gravity-drain tank, P/PI/PID control, linearized vs nonlinear response, synchronized charts, replay.

Tabs: Simulator, Theory, Source, Tests, About and AI process.

## Run locally
    python3 -m http.server 8000     # then open http://localhost:8000
## Test the engine
    node tests/test_engine.js
## Publish with GitHub Pages
Settings > Pages > Build and deployment > Source: "Deploy from a branch", branch `main`, folder `/ (root)`.
