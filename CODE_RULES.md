## Typing

- Prefer concrete types over `Any` in type annotations. Use `Any` only when the type is genuinely unknown or comes from an untyped external API.
- Do not use duck typing or dynamic attribute access/mutation. Interfaces must be declared with concrete types; do not use `__setattr__`, `setattr()`, `__getattr__`, `__getattribute__`, `__delattr__`, `getattr()`, `hasattr()`, `callable()`, or similar mechanisms to create, inspect, or dispatch undeclared attributes.
- Do not use `Protocol`. Annotate with the concrete production class; for handles from untyped external APIs, annotate as the concrete class when available, otherwise as `object` — do not introduce a Protocol wrapper.
- Do not use `if TYPE_CHECKING:` branches in source or tests. When a type import would create a cycle or pull in an overly heavy dependency, move the shared type or interface to a lower-level module and import it normally.
- Do not use `from __future__ import annotations` as a workaround for type-only imports; it stringifies every annotation in the module and hides real types from runtime introspection.

## Design Discipline

- Follow "do not add an entity unless necessary" ("如无必要勿增实体"). An entity includes a file, module, class, adapter, manager, provider, wrapper, value object, configuration field, state layer, cache, lock, or lifecycle abstraction.
- Add an entity only for a concrete current production requirement that existing owners cannot satisfy cleanly. State why the existing design is insufficient and give the new entity a clear responsibility and owner.
- Prefer deleting, merging, simplifying, or reusing existing code over introducing another abstraction. A smaller diff and fewer concepts are design goals, not merely implementation details.
- Do not add speculative extension points, compatibility branches, fallback paths, caches, concurrency controls, lifecycle managers, or configuration switches for requirements that do not exist yet.
- Test convenience alone does not justify a new production entity. Do not add production interfaces or indirection solely to make mocks, fakes, or fixtures easier to construct.
- Avoid overdesign. Implement the smallest complete change that satisfies the current requirement and its verified failure modes.

## Test Code

- Duck typing is also prohibited in tests. Test doubles and fixtures must expose explicit, typed fields and methods that satisfy a concrete type.
- Do not create empty placeholder classes and attach attributes dynamically, such as `class FakeEnv: pass` followed by `[env.foo](http://env.foo) = ...`. Define the required test interface explicitly with a class, `dataclass`, or typed test implementation.
- Do not introduce hand-written fakes, stubs, or spies for internal project dependencies. Use real project classes, value objects, and real assets (registry CSV, task directories, minimal scene files).
- Mock only expensive external boundaries such as GPU inference, network calls, GUI integration, and external services. Use `spec` or `autospec` so the mock is checked against the declared production contract.
- Test cleanup must reduce both test count and test code size; do not trade fewer test functions for more test infrastructure.

## Before Committing

Run these commands before committing code:

```bash
uv run --no-sync ruff format .
uv run --no-sync ruff check . --fix
npx prettier --write .
```
