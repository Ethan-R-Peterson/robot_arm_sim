# Running this project's tests

The autograder requires `make test` to invoke `tests/run_tests.py`. The Makefile uses:

```make
test:
	python3 tests/run_tests.py
```

Run `make test` from the Python project directory, or invoke
`python3 tests/run_tests.py` directly. The runner discovers `test_*.py` files,
runs their unittest cases, and exits nonzero if any test fails or no tests exist.

The checkpoint and final tests start temporary runtimes on unused local ports.
They can run alongside `make run`; saved choreography tests use temporary
directories. Local TCP and HTTP access is needed for integration tests.
The choreography fixture is in `tests/fixtures/` so removing a demo choreography
does not break the suite.

`browser_smoke.py` is an optional browser check and is excluded from the standard
runner. It requires an already-installed Playwright and Chromium.
