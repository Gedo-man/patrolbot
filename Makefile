# Common commands. `make help` lists them.
PY ?= python

help:        ## show this help
	@grep -E '^[a-z]+:.*##' Makefile | sed 's/:.*##/\t/'
venv:        ## create .venv and install everything
	$(PY) -m venv .venv && .venv/bin/pip install -r requirements.txt && .venv/bin/pip install -e ".[dev]"
worlds:      ## regenerate the bundled worlds
	$(PY) scripts/make_worlds.py
test:        ## run unit tests
	$(PY) -m pytest -q
demo:        ## one exploration run in the office world
	$(PY) -m patrolbot.runner --config configs/office_nearest.yaml --seeds 0
bench:       ## every config x every seed, then the comparison table + plot
	for c in configs/*.yaml; do $(PY) -m patrolbot.runner --config $$c; done
	$(PY) scripts/compare.py
view:        ## open the robot alone in the MuJoCo viewer
	$(PY) -m mujoco.viewer --mjcf robots/patrolbot.xml
