# Porting notes (JS reference -> C#)

Things in `reference/core.js` that do not translate one to one. Check this list when porting a module.

| JS | C# | Why it matters |
|----|----|----------------|
| `Math.hypot(...)`, `len`, `nrm`, `qnorm` | `MathUtil.Hypot` (port of V8's algorithm) | V8 scales and Kahan-sums; `Math.Sqrt(x*x+y*y)` differs in the last bit. Bit-exact, tested. |
| `Math.sin/cos/tan/atan2/asin/acos/exp/log/pow` | `System.Math` | V8 uses its fdlibm port, .NET the platform libm: 1-2 ulp apart. Accepted (DECISIONS.md); compare such results with a tolerance, not bit for bit. |
| `Math.sign(x) \|\| 1` | `MathUtil.SignOrOne` | Also maps -0 and NaN to 1. |
| `x \|\| 1` on numbers | `MathUtil.OrOne` or an explicit check | `0` and `NaN` are both falsy in JS. |
| `Math.round(x)` | not `Math.Round(x)` | JS rounds .5 towards +infinity; .NET's default is banker's rounding (to even). Use `Math.Floor(x + 0.5)` and check the 0.49999999999999994 edge case. |
| `Float32Array`, `Uint8Array` | `float[]`, `byte[]` | Values stored in a `Float32Array` are rounded to float32: write `(float)(...)`. JS reads them back as double; in C# `float - float` stays in float precision, so read into a `double` first (see `ValueNoise`). |
| `a \| 0`, `>>> 0`, `Math.imul` | `unchecked` `int`/`uint` arithmetic | JS bit operations work on int32/uint32 (see `Rng`). |
| `Math.random` | never | Only used in `truthError` debug metrics (default argument); pass a seeded `Rng` instead. |
| Object/Map iteration order | explicit ordering | Insertion-ordered in JS; never rely on `Dictionary` order in C# simulation code. |
