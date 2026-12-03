<!--
Thanks for opening a PR! Reviewers on this team are often undergrads in CS/CPEG who
haven't seen this part of the code yet. Write so they can follow it without asking:
spell out acronyms the first time, link files, and say *why*, not only *what*.
Delete any hint comment (like this one) once you have filled in its section.
-->

## What and why

<!--
2–5 sentences in plain language. What does this PR add or change, and what problem
does it solve? A first-year student should get the gist from this section alone.
-->

## How it works

<!--
The key idea in a few bullets. Then a suggested reading order, for example:
  1. `lift_config/units.py` (start here: small and self-contained)
  2. `lift_config/schema.py`
  3. tests in `tests/test_config.py` show how it is used
Define any domain term a CS student might not know (CG, PWM, NED frame, SITL...).
-->

## How to test

<!-- Exact commands a reviewer can copy and paste on a fresh Ubuntu / WSL2 machine. -->

```bash
python3 -m venv .venv && source .venv/bin/activate
pip install -e ".[dev]"
pytest
ruff check . && ruff format --check .
mypy
```

<!-- Add any extra commands (e.g. running a scenario) and what output to expect. -->

## Hardware safety

<!--
This code will eventually fly a real aircraft. Could this change affect real hardware
(firmware params, motor output, control)? If it only touches simulation or tooling, say
"None: simulation/tooling only" and explain why in one line.
-->

## Checklist

- [ ] `pytest`, `ruff check .`, `ruff format --check .` and `mypy` pass locally
- [ ] New physics has a unit test with a hand-checkable answer (hover, free fall, pure torque...)
- [ ] Code uses SI units internally; yaml keys carry a unit suffix (`_lb`, `_in`, ...)
- [ ] No number describing the aircraft, motor or battery is hard-coded in Python
- [ ] No value in `aircraft/*.yaml` was changed to make a test pass (Mechanical/Electrical own it)
- [ ] Guesses are marked `# ESTIMATE`; real values name their source (datasheet, test, CAD)
- [ ] No new dependency, or the team agreed to it first
- [ ] README, docstrings and `CLAUDE.md` are updated for anything that changed

## Known limitations and questions for reviewers

<!--
What is deliberately left out, what you are unsure about, and where you want a
second pair of eyes. "Nothing" is a fine answer.
-->
