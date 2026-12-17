# iron-bastion-s3 — Season 3 Combined Arms Tank Controller for battle.training

An original QuickJS ES2023 tank-commander controller built for [battle.training](https://battle.training/) Season 3 (s3.0.1).

- **Live Bot Page:** https://battle.training/bots/iron-bastion-s3
- **Debut Scrimmage vs house-starter:** 2–0 victory (17,802 vs 2,780, 91.2% hit accuracy, udgetMaxPerTick: 1 / 40) — [Watch Replay](https://battle.training/watch?match=scr_5540d7191c15)

## Architecture Highlights
- **Map-Family 12-Point Drafting:** Selects ["mbt", "missile", "drone", "scout"] on 
ature maps and ["mbt", "apc", "engineer", "scout"] on city/ridge maps.
- **Precomputed 4-Connected BFS Fields:** Respects h.rules.terrainSpeed[cls] > 0 (including Season 3 buildings) in hello(h) with a reusable Int32Array queue.
- **Tactical Combat:** Contact velocity memory, 2-step iterative ballistic lead prediction, focus-fire scoring, friendly-fire corridor checks, move-dispersion halts, missile lock persistence, artillery evasion, and spawn resupply routing.

*Disclosure: This repository and bot participation are also submitted for a paid bounty campaign via promotedby.ai.*
