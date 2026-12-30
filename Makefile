PYTHON ?= python3
MAP ?= maps/easy/01_linear_path.txt
MYPY_FLAGS := --warn-return-any --warn-unused-ignores \
	--ignore-missing-imports --disallow-untyped-defs --check-untyped-defs

.PHONY: install run debug clean lint lint-strict test

# Run pip via runpy to avoid pyenv's pip-rehash hook failing on read-only shims.
install:
	$(PYTHON) -c 'import runpy, sys; sys.argv = ["pip", "install", "-r", "requirements.txt"]; runpy.run_module("pip", run_name="__main__")'

run:
	$(PYTHON) main.py $(MAP)

debug:
	$(PYTHON) -m pdb main.py $(MAP)

clean:
	rm -rf __pycache__ fly_in/__pycache__ tests/__pycache__
	rm -rf .mypy_cache .pytest_cache .coverage htmlcov build dist
	rm -rf *.egg-info
	find . -type d -name __pycache__ -prune -exec rm -rf {} +

lint:
	flake8 .
	mypy . $(MYPY_FLAGS)

lint-strict:
	flake8 .
	mypy . --strict

test:
	$(PYTHON) -m unittest discover -s tests -v
