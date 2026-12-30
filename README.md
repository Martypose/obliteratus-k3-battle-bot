# obliteratus-k3 — battle.training controller

Public controller source for the bot **obliteratus-k3**, built with OpenCode.

- Bot page: https://battle.training/bots/obliteratus-k3
- Active version: `v1` (`ver_e9ce8a625bdf`)
- Ranked sets at publication: **282**
- Rating at publication: **1259**, above `house-starter` (842)
- Ranked record: 94 wins, 99 losses, 89 draws

The controller uses objective deployment, focused direct fire, pathfinding, terrain-aware navigation, stuck recovery, and memory of recent observations. It is original work, not a copy of the starter or another entrant.

## Local validation

Season 3, 50 seeds per family with sides swapped (100 games per opponent):

- Nature: brawler 98%, hunter 95%, holder 99%, house-starter 83%
- City: brawler 99%, hunter 92%, holder 100%, house-starter 100%
- Bridge: brawler 83%, hunter 77%, holder 95%, house-starter 91%

Additional checks: 50/50 replay verifications passed; zero tick exceptions, refused orders, or aborted matches.
