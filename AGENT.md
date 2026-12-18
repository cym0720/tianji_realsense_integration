## Source Code Organization

### 1. Single Main Source Directory

- `src/` must be the primary and authoritative location for all project business logic.
- All core modules, reusable functions, classes, algorithms, and application components must be implemented under `src/`.
- Use a consistent package structure under `src/<project_name>/`.
- Do not scatter core business logic across the project root, `scripts/`, `tests/`, or other directories.

### 2. Separation of Responsibilities

- `src/`: Core application and business logic.
- `scripts/`: Thin execution entry points that import and invoke modules from `src/`.
- `tests/`: Unit, integration, and regression tests.
- `configs/`: Runtime and experiment configurations.
- `docs/`: Architecture, decisions, plans, and technical documentation.
- `data/`: Dataset assets.
- `checkpoints/`: Model checkpoints.
- `experiments/`: Experiment metadata and reports.
- `outputs/`: Temporary execution outputs.

### 3. Entry Point Requirements

- Define official application entry points explicitly.
- Prefer package entry points such as `python -m project_name` or registered CLI commands.
- Execution scripts must reuse existing implementations in `src/`.
- Do not duplicate business logic in multiple entry-point scripts.
- Keep scripts lightweight and focused on argument parsing, configuration loading, and function invocation.

### 4. Import and Dependency Rules

- Use consistent package imports.
- Avoid modifying `sys.path` to work around incorrect project structure.
- Avoid circular dependencies.
- Keep module dependencies explicit.
- Do not create duplicate implementations of existing functionality.

### 5. Existing Project Compatibility

- Before introducing or restructuring `src/`, inspect the existing project layout.
- Do not blindly move existing files into `src/`.
- For legacy projects, propose a migration plan and preserve existing entry points and interfaces.
- Obtain authorization before large-scale directory restructuring.

### 6. Enforcement

- Every new core feature must be implemented under `src/`.
- Every new execution script must call the corresponding implementation under `src/`.
- Review changes to ensure that business logic has not been improperly placed outside `src/`.
- Document any justified exceptions.