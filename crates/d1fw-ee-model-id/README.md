# d1fw-ee-model-id

The end-effector model id: the descriptor's `model` (`end_effector.shm/1`),
which names one end-effector model.

```text
<maker>/<model>      each segment ^[a-z0-9][a-z0-9-]*$, at most 64 bytes in all
```

- `validate(id)` — the grammar only; an alias is refused.
- `parse(id)` — an id in the grammar, or an alias of `ALIASES` resolved to
  the id that replaces it (`ModelId::alias` keeps the spelling it came
  from). Aliases are accepted until the next major release.
- `module_name(id)` — the module path of the model: the two segments joined
  by `.`, each `-` as `_` (`robotera/xhand1-lite` → `robotera.xhand1_lite`).

Provider ids and a recording's robot type are not derived from a model id
here. The crate has no dependencies.

`python/d1_ee_model_id.py` at the repository root is the same three functions
in one standard-library Python file. Both are held to the files in
`tests/fixtures/`: `model-id.txt` (accept and refuse cases of `validate`),
`aliases.txt` (the alias table, entry for entry) and `module-name.txt`. The
grammar and the alias table are described in `docs/third-party-providers.md`,
section 4.
