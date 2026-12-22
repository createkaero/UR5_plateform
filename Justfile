set default-list := true

# Run unit tests
test:
    uv run pytest

# Linting and type checks
check:
    ruff format --check
    ruff check
    pyrefly check

# Format python source files with Ruff
format:
    ruff format

# Run app
run:
    uv run ur5-plateform
